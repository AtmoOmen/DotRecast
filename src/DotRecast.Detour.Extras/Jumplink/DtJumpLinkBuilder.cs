using System;
using System.Collections.Generic;
using System.Linq;
using DotRecast.Core;
using DotRecast.Core.Numerics;
using DotRecast.Recast;

namespace DotRecast.Detour.Extras.Jumplink;

public class DtJumpLinkBuilder
{
    private readonly DtEdgeExtractor        edgeExtractor      = new();
    private readonly DtNavMeshGroundSampler groundSampler      = new();
    private readonly DtTrajectorySampler    trajectorySampler  = new();
    private readonly DtJumpSegmentBuilder   jumpSegmentBuilder = new();

    private readonly List<DtJumpEdge[]>                                                                                           edges;
    private readonly IList<RcBuilderResult>                                                                                       results;
    private readonly Dictionary<(RcBuilderResult Result, float AgentRadius, float AgentHeight, float AgentClimb), DtNavMeshQuery> groundQueries = [];

    public DtJumpLinkBuilder
    (
        IList<RcBuilderResult> results
    )
    {
        this.results = results;
        edges        = [.. results.Select(r => edgeExtractor.ExtractEdges(r.Mesh))];
    }

    public List<DtJumpLink> Build
    (
        DtJumpLinkBuilderConfig acfg,
        DtJumpLinkType          type
    )
    {
        var links = new List<DtJumpLink>();

        for (var tile = 0; tile < results.Count; tile++)
        {
            var tileEdges = edges[tile];

            if (tileEdges.Length == 0)
            {
                continue;
            }

            var query = GetGroundQuery(acfg, results[tile]);

            if (query == null)
            {
                continue;
            }

            var minLengthSq = acfg.minEdgeLength * acfg.minEdgeLength;

            foreach (var edge in tileEdges)
            {
                var sampler  = DtEdgeSamplerFactory.Get(acfg, type, edge);
                var start    = sampler.start;
                var lengthSq = RcVec.Dist2DSqr(start.p, start.q);

                if (lengthSq < minLengthSq)
                {
                    // 插值舍入可能改变临界长度，用实际采样点的包围盒判断上界。
                    var count = Math.Max(2, (int)MathF.Ceiling(MathF.Sqrt(lengthSq) / acfg.cellSize));
                    var min   = RcVec3f.Min(start.p, start.q);
                    var max   = RcVec3f.Max(start.p, start.q);

                    for (var i = 1; i < count - 1; ++i)
                    {
                        var point = RcVec3f.Lerp(start.p, start.q, i / (float)(count - 1));
                        min = RcVec3f.Min(min, point);
                        max = RcVec3f.Max(max, point);
                    }

                    if (RcVec.Dist2DSqr(min, max) < minLengthSq)
                    {
                        continue;
                    }
                }

                groundSampler.Sample(acfg, sampler, query);
                trajectorySampler.Sample(acfg, results[tile].SolidHeightfiled, sampler);
                var segments = jumpSegmentBuilder.Build(acfg, sampler);
                BuildJumpLinks(acfg, sampler, segments, query, links);
            }
        }

        return links;
    }

    private DtNavMeshQuery GetGroundQuery
    (
        DtJumpLinkBuilderConfig acfg,
        RcBuilderResult         result
    )
    {
        var key = (result, acfg.agentRadius, acfg.agentHeight, acfg.agentClimb);

        if (!groundQueries.TryGetValue(key, out var navMeshQuery))
        {
            navMeshQuery       = DtNavMeshGroundSampler.CreateQuery(result, acfg.agentRadius, acfg.agentHeight, acfg.agentClimb);
            groundQueries[key] = navMeshQuery;
        }

        return navMeshQuery;
    }


    private static void BuildJumpLinks
    (
        DtJumpLinkBuilderConfig acfg,
        DtEdgeSampler           es,
        DtJumpSegment[]         jumpSegments,
        DtNavMeshQuery          query,
        List<DtJumpLink>        links
    )
    {
        var minLengthSq = acfg.minEdgeLength * acfg.minEdgeLength;

        foreach (var js in jumpSegments)
        {
            if (js.samples <= 0)
                continue;

            var sp  = es.start.gsamples[js.startSample].p;
            var sq  = es.start.gsamples[js.startSample + js.samples - 1].p;
            var end = es.end[js.groundSegment];
            var ep  = end.gsamples[js.startSample].p;
            var eq  = end.gsamples[js.startSample + js.samples - 1].p;
            var d   = Math.Min(RcVec.Dist2DSqr(sp, sq), RcVec.Dist2DSqr(ep, eq));

            if (d < minLengthSq)
                continue;

            if (acfg.walkableDetourRatio > 0f)
            {
                var midIndex = js.startSample + (js.samples / 2);
                var midStart = es.start.gsamples[midIndex].p;
                var midEnd   = end.gsamples[midIndex].p;

                if (IsAlreadyEasilyWalkable(query, acfg, midStart, midEnd))
                    continue;
            }

            var link = new DtJumpLink();
            links.Add(link);
            link.startSamples = RcArrays.CopyOf(es.start.gsamples, js.startSample, js.samples);
            link.endSamples   = RcArrays.CopyOf(end.gsamples,      js.startSample, js.samples);
            link.start        = es.start;
            link.end          = end;
            link.trajectory   = es.trajectory;

            for (var j = 0; j < link.nspine; ++j)
            {
                var u = (float)j / (link.nspine - 1);
                var p = es.trajectory.Apply(sp, ep, u);
                link.spine0[j * 3]       = p.X;
                link.spine0[(j * 3) + 1] = p.Y;
                link.spine0[(j * 3) + 2] = p.Z;

                p                        = es.trajectory.Apply(sq, eq, u);
                link.spine1[j * 3]       = p.X;
                link.spine1[(j * 3) + 1] = p.Y;
                link.spine1[(j * 3) + 2] = p.Z;
            }
        }
    }

    private static bool IsAlreadyEasilyWalkable
    (
        DtNavMeshQuery          query,
        DtJumpLinkBuilderConfig acfg,
        RcVec3f                 start,
        RcVec3f                 end
    )
    {
        var extents = new RcVec3f(acfg.cellSize * 2f, acfg.agentClimb * 2f, acfg.cellSize * 2f);

        if (query.FindNearestPoly(start, extents, DtQueryNoOpFilter.Shared, out var startRef, out _, out _).Failed() ||
            startRef == 0                                                                                            ||
            query.FindNearestPoly(end, extents, DtQueryNoOpFilter.Shared, out var endRef, out _, out _).Failed()     ||
            endRef == 0)
            return false;

        if (startRef == endRef)
            return true;

        Span<long> polyPath = stackalloc long[16];
        var        status   = query.FindPath(startRef, endRef, start, end, DtQueryNoOpFilter.Shared, polyPath, out var polyCount, polyPath.Length);

        if (status.Failed()              ||
            status.IsPartial()           ||
            polyCount               <= 0 ||
            polyPath[polyCount - 1] != endRef)
            return false;

        Span<DtStraightPath> straightPath = stackalloc DtStraightPath[16];

        if (query.FindStraightPath(start, end, polyPath, polyCount, straightPath, out var straightCount, straightPath.Length, 0).Failed() ||
            straightCount < 2)
            return false;

        var pathDist = 0f;

        for (var i = 1; i < straightCount; ++i)
            pathDist += RcVec.Dist2D(straightPath[i - 1].pos, straightPath[i].pos);

        var directDist = RcVec.Dist2D(start, end);
        return pathDist <= (directDist * acfg.walkableDetourRatio) + acfg.walkableDetourMargin;
    }

    public List<DtJumpEdge[]> GetEdges() =>
        edges;
}
