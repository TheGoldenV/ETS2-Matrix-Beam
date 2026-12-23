using System.Numerics;
using ETS2LA.Game.Data;
using ETS2LA.State;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;

namespace MatrixBeam;

/// <summary>
///  The roads and junctions round the truck from ETS2LA's map (the same calls FSD Awareness uses for its lanes), as RoadItems
///  for MapRule. Each piece's lanes are worked out once and kept by uid; the area is read again once the truck has moved 40 m.
/// </summary>
public sealed class MapSource
{
    private readonly Func<MapData?> getMap;

    /// <summary>getMap: where the map comes from. The app's own by default; the offline test (maptests\realmap) passes one it loaded.</summary>
    public MapSource(Func<MapData?>? getMap = null) { this.getMap = getMap ?? (() => ApplicationState.Current.RunningGame?.GetMapData()); }

    private readonly Dictionary<ulong, RoadItem> cache = new();
    private Vector3 areaAt = new(float.NaN);
    private float areaM;
    private MapRule.LaneGrid? grid;
    public int Pieces { get; private set; }
    public int Roads { get; private set; }
    public int Junctions { get; private set; }
    public int JunctionsWithoutLanes { get; private set; }
    public string LastError { get; private set; } = "";

    /// <summary>The lane grid round `at`, or null without a map (not loaded yet, or no game).</summary>
    public MapRule.LaneGrid? Around(Vector3 at, float radius, out bool rebuilt)
    {
        rebuilt = false;
        if (grid != null && Vector3.Distance(at, areaAt) < 40f && MathF.Abs(radius - areaM) < 1f) return grid;
        MapData? map = getMap();
        if (map == null) { grid = null; return null; }

        var found = new Dictionary<ulong, MapItem>();
        foreach (var node in map.Nodes.Within(at.X - radius, at.Z - radius, at.X + radius, at.Z + radius))
            foreach (var side in new[] { node.ForwardItem, node.BackwardItem })
                if (side is Road or Prefab) found[((MapItem)side).Uid] = (MapItem)side;

        if (cache.Count > 6000) cache.Clear();
        var items = new List<RoadItem>(found.Count);
        int roads = 0, junctions = 0, bare = 0;
        foreach (var (uid, item) in found)
        {
            if (!cache.TryGetValue(uid, out var ri)) cache[uid] = ri = Make(item);
            items.Add(ri);
            if (ri.Junction) { junctions++; if (ri.Lanes.Count == 0) bare++; } else roads++;
        }
        Pieces = items.Count; Roads = roads; Junctions = junctions; JunctionsWithoutLanes = bare;
        grid = new MapRule.LaneGrid(items);
        areaAt = at;
        areaM = radius;
        rebuilt = true;
        return grid;
    }

    public void Forget() { cache.Clear(); grid = null; areaAt = new(float.NaN); }

    private RoadItem Make(MapItem item)
    {
        var ri = new RoadItem { Uid = item.Uid };
        try
        {
            if (item is Road road)
            {
                ri.Nodes = [road.Node.Uid, road.ForwardNode.Uid];
                ri.NodePos = [road.Node.Position, road.ForwardNode.Position];
                var parsed = new ParsedRoad(road);
                int steps = (int)Math.Clamp(road.Length / 4f, 2f, 60f);
                foreach (Side side in new[] { Side.Left, Side.Right })
                    for (int i = 0; i < parsed.GetLaneCount(side); i++)
                        ri.Lanes.Add(Enumerable.Range(0, steps + 1).Select(k => parsed.InterpolateLane((float)k / steps, side, i).Position).ToArray());
                if (ri.Lanes.Count == 0) // a road without AI lanes (a track, a yard road): its centre line
                    ri.Lanes.Add(Enumerable.Range(0, steps + 1).Select(k => road.InterpolateCurve((float)k / steps).Position).ToArray());
            }
            else if (item is Prefab prefab)
            {
                ri.Junction = true;
                ri.Nodes = prefab.Nodes.Select(n => n.Uid).ToArray();
                ri.NodePos = prefab.Nodes.Select(n => n.Position).ToArray();
                var parsed = new ParsedPrefab(prefab);
                Func<Vector3, Vector3>? toWorld = WorldTransform(parsed);
                if (toWorld != null && parsed.Descriptor != null)
                    foreach (var curve in parsed.Descriptor.NavCurves)
                        ri.Lanes.Add(Sample(curve, toWorld).ToArray());
            }
        }
        catch (Exception e) { LastError = $"{item.GetType().Name} {item.Uid:X}: {e.Message}"; } // an odd piece just has fewer lanes
        return ri;
    }

    // ---- from FSD Awareness's PrefabGeometry.cs (blindspot-beeper) ----

    // Maps the junction file's own coordinates onto the world, using two of its nodes; every other node must land within 3 m.
    private static Func<Vector3, Vector3>? WorldTransform(ParsedPrefab prefab)
    {
        if (prefab.Prefab.Nodes.Count < 2) return null;
        var a = (Node)prefab.Prefab.Nodes[0];
        var b = (Node)prefab.Prefab.Nodes[1];
        Vector3 localA = prefab.GetControlNodeForNode(a).Position;
        Vector3 localB = prefab.GetControlNodeForNode(b).Position;
        float angle = MathF.Atan2(b.Position.Z - a.Position.Z, b.Position.X - a.Position.X)
                    - MathF.Atan2(localB.Z - localA.Z, localB.X - localA.X);
        float sin = MathF.Sin(angle), cos = MathF.Cos(angle);
        Vector3 worldA = a.Position;
        Vector3 ToWorld(Vector3 p)
        {
            Vector3 d = p - localA;
            return worldA + new Vector3(d.X * cos - d.Z * sin, d.Y, d.X * sin + d.Z * cos);
        }
        foreach (Node node in prefab.Prefab.Nodes)
        {
            Vector3 error = ToWorld(prefab.GetControlNodeForNode(node).Position) - node.Position;
            if (new Vector2(error.X, error.Z).Length() > 3f) return null;
        }
        return ToWorld;
    }

    // Points along one lane curve (cubic Hermite), from its start to its end.
    private static IEnumerable<Vector3> Sample(NavCurve curve, Func<Vector3, Vector3> toWorld)
    {
        Vector3 a = curve.StartPosition, b = curve.EndPosition;
        float length = Vector3.Distance(a, b);
        Vector3 Tangent(Quaternion rotation)
        {
            Vector3 t = Vector3.Transform(Vector3.UnitZ, rotation);
            return (Vector3.Dot(t, b - a) < 0 ? -t : t) * length;
        }
        Vector3 ta = Tangent(curve.StartRotation), tb = Tangent(curve.EndRotation);
        int steps = Math.Max(2, (int)(length / 2f));
        for (int i = 0; i <= steps; i++)
        {
            float t = (float)i / steps;
            float t2 = t * t, t3 = t2 * t;
            yield return toWorld(a * (2 * t3 - 3 * t2 + 1) + ta * (t3 - 2 * t2 + t) + b * (-2 * t3 + 3 * t2) + tb * (t3 - t2));
        }
    }
}
