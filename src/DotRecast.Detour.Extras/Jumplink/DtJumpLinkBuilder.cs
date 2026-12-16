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

            foreach (var edge in tileEdges)
            {
                var sampler     = DtEdgeSamplerFactory.Get(acfg, type, edge);
                var start       = sampler.start;
                var lengthSq    = RcVec.Dist2DSqr(start.p, start.q);
                var minLengthSq = 4 * acfg.agentRadius * acfg.agentRadius;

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
                BuildJumpLinks(acfg, sampler, segments, links);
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
        List<DtJumpLink>        links
    )
    {
        foreach (var js in jumpSegments)
        {
            var sp  = es.start.gsamples[js.startSample].p;
            var sq  = es.start.gsamples[js.startSample + js.samples - 1].p;
            var end = es.end[js.groundSegment];
            var ep  = end.gsamples[js.startSample].p;
            var eq  = end.gsamples[js.startSample + js.samples - 1].p;
            var d   = Math.Min(RcVec.Dist2DSqr(sp, sq), RcVec.Dist2DSqr(ep, eq));

            if (d >= 4 * acfg.agentRadius * acfg.agentRadius)
            {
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
    }

    public List<DtJumpEdge[]> GetEdges() =>
        edges;
}
