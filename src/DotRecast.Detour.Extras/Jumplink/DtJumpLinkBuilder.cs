using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using DotRecast.Core;
using DotRecast.Core.Numerics;
using DotRecast.Recast;

namespace DotRecast.Detour.Extras.Jumplink;

public class DtJumpLinkBuilder
{
    private readonly record struct QueryCacheKey
    (
        RcBuilderResult Result,
        float           AgentRadius,
        float           AgentHeight,
        float           AgentClimb
    );

    private readonly record struct AcceptedJumpLink
    (
        long    StartRef,
        long    EndRef,
        RcVec3f Start,
        RcVec3f End
    );

    private readonly DtEdgeExtractor                           edgeExtractor = new();
    private readonly DtNavMeshGroundSampler                    groundSampler = new();
    private readonly List<DtJumpEdge[]>                        edges;
    private readonly IList<RcBuilderResult>                    results;
    private readonly Dictionary<QueryCacheKey, DtNavMeshQuery> groundQueries = [];

    private readonly double edgeExtractionMs;

    private bool edgeExtractionReported;

    public DtJumpLinkBuildDiagnostics LatestDiagnostics { get; private set; } = new();

    public DtJumpLinkBuilder
    (
        IList<RcBuilderResult> results
    )
    {
        var stageStart = Stopwatch.GetTimestamp();
        this.results     = results;
        edges            = [.. results.Select(r => edgeExtractor.ExtractEdges(r.Mesh))];
        edgeExtractionMs = Stopwatch.GetElapsedTime(stageStart).TotalMilliseconds;
    }

    public List<DtJumpLink> Build
    (
        DtJumpLinkBuilderConfig acfg,
        DtJumpLinkType          type
    )
    {
        var diagnostics = new DtJumpLinkBuildDiagnostics
        {
            EdgeExtractionMs = edgeExtractionReported ?
                                   0d :
                                   edgeExtractionMs
        };
        LatestDiagnostics      = diagnostics;
        edgeExtractionReported = true;
        var links = new List<DtJumpLink>();

        for (var tile = 0; tile < results.Count; tile++)
        {
            var tileEdges = edges[tile];
            diagnostics.EdgeCount += tileEdges.Length;

            if (tileEdges.Length == 0)
            {
                continue;
            }

            var stageStart = Stopwatch.GetTimestamp();
            var query      = GetGroundQuery(acfg, results[tile], diagnostics);
            diagnostics.GroundQueryMs += Stopwatch.GetElapsedTime(stageStart).TotalMilliseconds;

            if (query == null)
            {
                continue;
            }

            var minLengthSq        = acfg.minEdgeLength * acfg.minEdgeLength;
            var filterMicroIslands = acfg.SampleSpacing > 0f && type.Bit == DtJumpLinkType.EDGE_CLIMB_DOWN_BIT;
            var acceptedGrid = acfg.SampleSpacing > 0f ?
                                   new Dictionary<(int CellX, int CellZ), List<AcceptedJumpLink>>() :
                                   null;

            foreach (var edge in tileEdges)
            {
                if (filterMicroIslands &&
                    edge.IsIsolated    &&
                    edge.PolyArea < DROP_DOWN_MIN_ISOLATED_POLY_AREA)
                {
                    diagnostics.IsolatedEdgeCount++;
                    continue;
                }

                var sampler  = DtEdgeSamplerFactory.Get(acfg, type, edge);
                var start    = sampler.start;
                var lengthSq = RcVec.Dist2DSqr(start.p, start.q);

                if (lengthSq < minLengthSq)
                {
                    // 插值舍入可能改变临界长度，用实际采样点的包围盒判断上界。
                    var count = Math.Max(2, (int)MathF.Ceiling(MathF.Sqrt(lengthSq) / acfg.EdgeSampleStep));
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
                        diagnostics.ShortEdgeCount++;
                        continue;
                    }
                }

                stageStart = Stopwatch.GetTimestamp();
                groundSampler.Sample(acfg, sampler, query);
                diagnostics.GroundSampleMs    += Stopwatch.GetElapsedTime(stageStart).TotalMilliseconds;
                diagnostics.GroundSampleCount += sampler.start.gsamples.Length;
                foreach (var segment in sampler.end)
                    diagnostics.GroundSampleCount += segment.gsamples.Length;

                stageStart = Stopwatch.GetTimestamp();
                if (acceptedGrid != null)
                    DtTrajectorySampler.SampleKinematicsOnly(acfg, sampler, diagnostics);
                else
                    DtTrajectorySampler.Sample(acfg, results[tile].SolidHeightfiled, sampler, diagnostics);
                diagnostics.TrajectorySampleMs += Stopwatch.GetElapsedTime(stageStart).TotalMilliseconds;

                stageStart = Stopwatch.GetTimestamp();
                var segments = DtJumpSegmentBuilder.Build(acfg, sampler);
                diagnostics.SegmentBuildMs       += Stopwatch.GetElapsedTime(stageStart).TotalMilliseconds;
                diagnostics.SegmentGridCellCount += (long)sampler.start.gsamples.Length * sampler.end.Count;
                diagnostics.ReachableRegionCount += segments.Length;

                stageStart = Stopwatch.GetTimestamp();

                if (acceptedGrid != null)
                {
                    var deferredTrajectoryMs = BuildSparseJumpLinks
                    (
                        acfg,
                        type,
                        results[tile].SolidHeightfiled,
                        sampler,
                        segments,
                        query,
                        acceptedGrid,
                        links,
                        diagnostics
                    );
                    diagnostics.TrajectorySampleMs += deferredTrajectoryMs;
                    diagnostics.CandidateFilterMs  += Math.Max(0d, Stopwatch.GetElapsedTime(stageStart).TotalMilliseconds - deferredTrajectoryMs);
                }
                else
                {
                    BuildJumpLinks(acfg, sampler, segments, query, links, diagnostics);
                    diagnostics.CandidateFilterMs += Stopwatch.GetElapsedTime(stageStart).TotalMilliseconds;
                }
            }
        }

        return links;
    }

    private DtNavMeshQuery GetGroundQuery
    (
        DtJumpLinkBuilderConfig    acfg,
        RcBuilderResult            result,
        DtJumpLinkBuildDiagnostics diagnostics
    )
    {
        var key = new QueryCacheKey(result, acfg.agentRadius, acfg.agentHeight, acfg.agentClimb);

        if (!groundQueries.TryGetValue(key, out var navMeshQuery))
        {
            navMeshQuery       = DtNavMeshGroundSampler.CreateQuery(key.Result, key.AgentRadius, key.AgentHeight, key.AgentClimb);
            groundQueries[key] = navMeshQuery;
            diagnostics.GroundQueryBuildCount++;
        }

        return navMeshQuery;
    }

    private static void BuildJumpLinks
    (
        DtJumpLinkBuilderConfig    acfg,
        DtEdgeSampler              es,
        DtJumpSegment[]            jumpSegments,
        DtNavMeshQuery             query,
        List<DtJumpLink>           links,
        DtJumpLinkBuildDiagnostics diagnostics
    )
    {
        var minLengthSq = acfg.minEdgeLength * acfg.minEdgeLength;

        foreach (var js in jumpSegments)
        {
            if (js.samples <= 0)
                continue;

            var end = es.end[js.groundSegment];

            if (acfg.walkableDetourRatio <= 0f)
            {
                diagnostics.CandidateSampleCount += js.samples;
                TryEmitJumpLink(es, end, js.startSample, js.samples, minLengthSq, links, diagnostics);
                continue;
            }

            var runStart = -1;
            var segEnd   = js.startSample + js.samples;

            for (var sampleIndex = js.startSample; sampleIndex <= segEnd; ++sampleIndex)
            {
                var keep = sampleIndex < segEnd &&
                           !IsAlreadyEasilyWalkable(query, acfg, es.start.gsamples[sampleIndex].p, end.gsamples[sampleIndex].p, diagnostics);

                if (sampleIndex < segEnd)
                    diagnostics.CandidateSampleCount++;

                if (keep)
                {
                    if (runStart < 0)
                        runStart = sampleIndex;
                }
                else if (runStart >= 0)
                {
                    TryEmitJumpLink(es, end, runStart, sampleIndex - runStart, minLengthSq, links, diagnostics);
                    runStart = -1;
                }
            }
        }
    }

    private static void TryEmitJumpLink
    (
        DtEdgeSampler              es,
        DtGroundSegment            end,
        int                        startSample,
        int                        sampleCount,
        float                      minLengthSq,
        List<DtJumpLink>           links,
        DtJumpLinkBuildDiagnostics diagnostics
    )
    {
        if (sampleCount <= 0)
            return;

        var sp = es.start.gsamples[startSample].p;
        var sq = es.start.gsamples[startSample + sampleCount - 1].p;
        var ep = end.gsamples[startSample].p;
        var eq = end.gsamples[startSample + sampleCount - 1].p;
        var d  = Math.Min(RcVec.Dist2DSqr(sp, sq), RcVec.Dist2DSqr(ep, eq));

        if (d < minLengthSq)
            return;

        var link = new DtJumpLink();
        links.Add(link);
        diagnostics.GeneratedLinkCount++;
        link.startSamples = RcArrays.CopyOf(es.start.gsamples, startSample, sampleCount);
        link.endSamples   = RcArrays.CopyOf(end.gsamples,      startSample, sampleCount);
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

    private static double BuildSparseJumpLinks
    (
        DtJumpLinkBuilderConfig                                    acfg,
        DtJumpLinkType                                             type,
        RcHeightfield                                              solid,
        DtEdgeSampler                                              es,
        DtJumpSegment[]                                            jumpSegments,
        DtNavMeshQuery                                             query,
        Dictionary<(int CellX, int CellZ), List<AcceptedJumpLink>> acceptedGrid,
        List<DtJumpLink>                                           links,
        DtJumpLinkBuildDiagnostics                                 diagnostics
    )
    {
        var minLengthSq          = acfg.minEdgeLength         * acfg.minEdgeLength;
        var sampleSpacingSq      = acfg.SampleSpacing         * acfg.SampleSpacing;
        var adjacentMergeDistSq  = acfg.AdjacentMergeDistance * acfg.AdjacentMergeDistance;
        var endMergeDist         = acfg.AdjacentMergeDistance * 1.25f;
        var endMergeDistSq       = endMergeDist               * endMergeDist;
        var cellSize             = MathF.Max(acfg.SampleSpacing, acfg.AdjacentMergeDistance);
        var invCellSize          = 1f / cellSize;
        var navMesh              = query.GetAttachedNavMesh();
        var filterMicroIslands   = type.Bit == DtJumpLinkType.EDGE_CLIMB_DOWN_BIT;
        var deferredTrajectoryMs = 0d;

        foreach (var js in jumpSegments)
        {
            if (js.samples <= 0)
                continue;

            var end         = es.end[js.groundSegment];
            var sp          = es.start.gsamples[js.startSample].p;
            var sq          = es.start.gsamples[js.startSample + js.samples - 1].p;
            var ep          = end.gsamples[js.startSample].p;
            var eq          = end.gsamples[js.startSample + js.samples - 1].p;
            var startSpanSq = RcVec.Dist2DSqr(sp, sq);
            var endSpanSq   = RcVec.Dist2DSqr(ep, eq);

            if (Math.Min(startSpanSq, endSpanSq) < minLengthSq)
                continue;

            var spanLen    = MathF.Sqrt(startSpanSq);
            var count      = Math.Max(1, (int)MathF.Ceiling(spanLen / acfg.SampleSpacing));
            var lastOffset = js.samples - 1;
            var prevIndex  = -1;

            for (var k = 0; k < count; ++k)
            {
                var offset = lastOffset == 0 ?
                                 0 :
                                 (int)MathF.Round((k + 0.5f) / count * lastOffset);
                var sampleIndex = js.startSample + offset;

                if (sampleIndex == prevIndex)
                    continue;

                prevIndex = sampleIndex;

                var outcome = TryAcceptSparseCandidate
                (
                    acfg,
                    solid,
                    es,
                    js.groundSegment,
                    sampleIndex,
                    query,
                    navMesh,
                    filterMicroIslands,
                    acceptedGrid,
                    invCellSize,
                    sampleSpacingSq,
                    adjacentMergeDistSq,
                    endMergeDistSq,
                    links,
                    diagnostics,
                    ref deferredTrajectoryMs
                );

                if (outcome != SparseCandidateOutcome.CollisionRejected)
                    continue;

                TryAcceptFallbackCandidate
                (
                    acfg,
                    solid,
                    es,
                    js,
                    sampleIndex,
                    query,
                    navMesh,
                    filterMicroIslands,
                    acceptedGrid,
                    invCellSize,
                    sampleSpacingSq,
                    adjacentMergeDistSq,
                    endMergeDistSq,
                    links,
                    diagnostics,
                    ref deferredTrajectoryMs
                );
            }
        }

        return deferredTrajectoryMs;
    }

    private enum SparseCandidateOutcome
    {
        Filtered,
        CollisionRejected,
        Accepted
    }

    private static SparseCandidateOutcome TryAcceptSparseCandidate
    (
        DtJumpLinkBuilderConfig                                    acfg,
        RcHeightfield                                              solid,
        DtEdgeSampler                                              es,
        int                                                        groundSegmentIndex,
        int                                                        sampleIndex,
        DtNavMeshQuery                                             query,
        DtNavMesh                                                  navMesh,
        bool                                                       filterMicroIslands,
        Dictionary<(int CellX, int CellZ), List<AcceptedJumpLink>> acceptedGrid,
        float                                                      invCellSize,
        float                                                      sampleSpacingSq,
        float                                                      adjacentMergeDistSq,
        float                                                      endMergeDistSq,
        List<DtJumpLink>                                           links,
        DtJumpLinkBuildDiagnostics                                 diagnostics,
        ref double                                                 deferredTrajectoryMs
    )
    {
        var end         = es.end[groundSegmentIndex];
        var startSample = es.start.gsamples[sampleIndex];
        var endSample   = end.gsamples[sampleIndex];

        diagnostics.CandidateSampleCount++;
        diagnostics.PolyResolutionCount++;

        if (!TryResolvePolyPair(query, acfg, startSample.p, endSample.p, out var startRef, out var endRef))
        {
            diagnostics.PolyResolutionFailureCount++;
            return SparseCandidateOutcome.Filtered;
        }

        if (startRef == endRef)
            return SparseCandidateOutcome.Filtered;

        if (filterMicroIslands &&
            (IsIsolatedMicroPoly(navMesh, startRef, DROP_DOWN_MIN_ISOLATED_POLY_AREA) ||
             IsIsolatedMicroPoly(navMesh, endRef,   DROP_DOWN_MIN_ISOLATED_POLY_AREA)))
            return SparseCandidateOutcome.Filtered;

        var cellX = (int)MathF.Floor(startSample.p.X * invCellSize);
        var cellZ = (int)MathF.Floor(startSample.p.Z * invCellSize);

        if (IsRedundantLink
                (navMesh, acceptedGrid, cellX, cellZ, startRef, endRef, startSample.p, endSample.p, sampleSpacingSq, adjacentMergeDistSq, endMergeDistSq))
        {
            diagnostics.RedundantCandidateCount++;
            return SparseCandidateOutcome.Filtered;
        }

        var trajStart = Stopwatch.GetTimestamp();
        var clear     = DtTrajectorySampler.HasClearTrajectory(acfg, solid, startSample.p, endSample.p, es.trajectory, diagnostics);
        deferredTrajectoryMs += Stopwatch.GetElapsedTime(trajStart).TotalMilliseconds;

        if (!clear)
            return SparseCandidateOutcome.CollisionRejected;

        diagnostics.ValidTrajectoryCount++;

        if (acfg.walkableDetourRatio > 0f &&
            IsAlreadyEasilyWalkable(query, acfg, startRef, endRef, startSample.p, endSample.p, diagnostics))
            return SparseCandidateOutcome.Filtered;

        var cellKey = (cellX, cellZ);

        if (!acceptedGrid.TryGetValue(cellKey, out var bucket))
        {
            bucket                = [];
            acceptedGrid[cellKey] = bucket;
        }

        bucket.Add(new(startRef, endRef, startSample.p, endSample.p));

        links.Add
        (
            new()
            {
                startSamples = [startSample],
                endSamples   = [endSample],
                start        = es.start,
                end          = end,
                trajectory   = es.trajectory
            }
        );
        diagnostics.GeneratedLinkCount++;
        return SparseCandidateOutcome.Accepted;
    }

    private static void TryAcceptFallbackCandidate
    (
        DtJumpLinkBuilderConfig                                    acfg,
        RcHeightfield                                              solid,
        DtEdgeSampler                                              es,
        DtJumpSegment                                              js,
        int                                                        centerSampleIndex,
        DtNavMeshQuery                                             query,
        DtNavMesh                                                  navMesh,
        bool                                                       filterMicroIslands,
        Dictionary<(int CellX, int CellZ), List<AcceptedJumpLink>> acceptedGrid,
        float                                                      invCellSize,
        float                                                      sampleSpacingSq,
        float                                                      adjacentMergeDistSq,
        float                                                      endMergeDistSq,
        List<DtJumpLink>                                           links,
        DtJumpLinkBuildDiagnostics                                 diagnostics,
        ref double                                                 deferredTrajectoryMs
    )
    {
        var minSample = js.startSample;
        var maxSample = js.startSample + js.samples - 1;

        for (var step = 1; step <= FALLBACK_EDGE_STEPS; ++step)
        {
            var left = centerSampleIndex - step;

            if (left >= minSample                                       &&
                es.end[js.groundSegment].gsamples[left].validTrajectory &&
                TryAcceptSparseCandidate
                (
                    acfg,
                    solid,
                    es,
                    js.groundSegment,
                    left,
                    query,
                    navMesh,
                    filterMicroIslands,
                    acceptedGrid,
                    invCellSize,
                    sampleSpacingSq,
                    adjacentMergeDistSq,
                    endMergeDistSq,
                    links,
                    diagnostics,
                    ref deferredTrajectoryMs
                ) ==
                SparseCandidateOutcome.Accepted)
                return;

            var right = centerSampleIndex + step;

            if (right <= maxSample                                       &&
                es.end[js.groundSegment].gsamples[right].validTrajectory &&
                TryAcceptSparseCandidate
                (
                    acfg,
                    solid,
                    es,
                    js.groundSegment,
                    right,
                    query,
                    navMesh,
                    filterMicroIslands,
                    acceptedGrid,
                    invCellSize,
                    sampleSpacingSq,
                    adjacentMergeDistSq,
                    endMergeDistSq,
                    links,
                    diagnostics,
                    ref deferredTrajectoryMs
                ) ==
                SparseCandidateOutcome.Accepted)
                return;
        }

        for (var deltaSeg = -1; deltaSeg <= 1; deltaSeg += 2)
        {
            var altSeg = js.groundSegment + deltaSeg;

            if ((uint)altSeg >= (uint)es.end.Count)
                continue;

            if (es.end[altSeg].gsamples[centerSampleIndex].validTrajectory &&
                TryAcceptSparseCandidate
                (
                    acfg,
                    solid,
                    es,
                    altSeg,
                    centerSampleIndex,
                    query,
                    navMesh,
                    filterMicroIslands,
                    acceptedGrid,
                    invCellSize,
                    sampleSpacingSq,
                    adjacentMergeDistSq,
                    endMergeDistSq,
                    links,
                    diagnostics,
                    ref deferredTrajectoryMs
                ) ==
                SparseCandidateOutcome.Accepted)
                return;
        }
    }

    private static bool TryResolvePolyPair
    (
        DtNavMeshQuery          query,
        DtJumpLinkBuilderConfig acfg,
        RcVec3f                 start,
        RcVec3f                 end,
        out long                startRef,
        out long                endRef
    )
    {
        var extents = new RcVec3f(acfg.cellSize * 2f, acfg.agentClimb * 2f, acfg.cellSize * 2f);

        if (query.FindNearestPoly(start, extents, DtQueryNoOpFilter.Shared, out startRef, out _, out _).Failed() ||
            startRef == 0)
        {
            endRef = 0;
            return false;
        }

        return !query.FindNearestPoly(end, extents, DtQueryNoOpFilter.Shared, out endRef, out _, out _).Failed() &&
               endRef != 0;
    }

    private static bool IsRedundantLink
    (
        DtNavMesh                                                  navMesh,
        Dictionary<(int CellX, int CellZ), List<AcceptedJumpLink>> acceptedGrid,
        int                                                        cellX,
        int                                                        cellZ,
        long                                                       startRef,
        long                                                       endRef,
        RcVec3f                                                    start,
        RcVec3f                                                    end,
        float                                                      sampleSpacingSq,
        float                                                      adjacentMergeDistSq,
        float                                                      endMergeDistSq
    )
    {
        for (var dx = -1; dx <= 1; ++dx)
        for (var dz = -1; dz <= 1; ++dz)
        {
            if (!acceptedGrid.TryGetValue((cellX + dx, cellZ + dz), out var bucket))
                continue;

            foreach (var existing in bucket)
            {
                if (existing.StartRef                      == startRef &&
                    existing.EndRef                        == endRef   &&
                    RcVec.Dist2DSqr(existing.Start, start) < sampleSpacingSq)
                    return true;

                if (adjacentMergeDistSq                    > 0f                  &&
                    MathF.Abs(existing.Start.Y - start.Y)  <= MERGE_MAX_DELTA_Y  &&
                    MathF.Abs(existing.End.Y   - end.Y)    <= MERGE_MAX_DELTA_Y  &&
                    RcVec.Dist2DSqr(existing.Start, start) < adjacentMergeDistSq &&
                    RcVec.Dist2DSqr(existing.End,   end)   < endMergeDistSq      &&
                    ArePolysWithinTwoHops(navMesh, existing.StartRef, startRef)  &&
                    ArePolysWithinTwoHops(navMesh, existing.EndRef,   endRef))
                    return true;
            }
        }

        return false;
    }

    private static bool ArePolysWithinTwoHops
    (
        DtNavMesh navMesh,
        long      polyRefA,
        long      polyRefB
    )
    {
        if (polyRefA == polyRefB)
            return true;

        navMesh.GetTileAndPolyByRefUnsafe(polyRefA, out var tileA, out var polyA);
        navMesh.GetTileAndPolyByRefUnsafe(polyRefB, out var tileB, out var polyB);

        if (tileA != tileB)
            return false;

        var targetNeiB = DtDetour.DecodePolyIdPoly(polyRefB) + 1;

        for (var i = 0; i < polyA.vertCount; ++i)
        {
            var neiA = polyA.neis[i];

            if (neiA == 0 || (neiA & DtDetour.DT_EXT_LINK) != 0)
                continue;

            if (neiA == targetNeiB)
                return true;

            for (var j = 0; j < polyB.vertCount; ++j)
            {
                if (polyB.neis[j] == neiA)
                    return true;
            }
        }

        return false;
    }

    private static bool IsIsolatedMicroPoly
    (
        DtNavMesh navMesh,
        long      polyRef,
        float     minArea
    )
    {
        navMesh.GetTileAndPolyByRefUnsafe(polyRef, out var tile, out var poly);

        for (var i = 0; i < poly.vertCount; ++i)
        {
            if (poly.neis[i] != 0)
                return false;
        }

        var verts = tile.data.verts;
        var v0    = poly.verts[0] * 3;
        var x0    = verts[v0];
        var z0    = verts[v0 + 2];
        var area2 = 0f;

        for (var i = 1; i < poly.vertCount - 1; ++i)
        {
            var v1 = poly.verts[i]     * 3;
            var v2 = poly.verts[i + 1] * 3;
            area2 += MathF.Abs(((verts[v1] - x0) * (verts[v2 + 2] - z0)) - ((verts[v2] - x0) * (verts[v1 + 2] - z0)));
        }

        return area2 * 0.5f < minArea;
    }

    private static bool IsAlreadyEasilyWalkable
    (
        DtNavMeshQuery             query,
        DtJumpLinkBuilderConfig    acfg,
        RcVec3f                    start,
        RcVec3f                    end,
        DtJumpLinkBuildDiagnostics diagnostics
    )
    {
        diagnostics.PolyResolutionCount++;

        if (!TryResolvePolyPair(query, acfg, start, end, out var startRef, out var endRef))
        {
            diagnostics.PolyResolutionFailureCount++;
            return false;
        }

        return startRef == endRef || IsAlreadyEasilyWalkable(query, acfg, startRef, endRef, start, end, diagnostics);
    }

    private static bool IsAlreadyEasilyWalkable
    (
        DtNavMeshQuery             query,
        DtJumpLinkBuilderConfig    acfg,
        long                       startRef,
        long                       endRef,
        RcVec3f                    start,
        RcVec3f                    end,
        DtJumpLinkBuildDiagnostics diagnostics
    )
    {
        var        directDist     = RcVec.Dist2D(start, end);
        var        maxAllowedDist = (directDist * acfg.walkableDetourRatio) + acfg.walkableDetourMargin;
        var        pathOption     = new DtFindPathOption(DtDefaultQueryHeuristic.Default, 0, 0, (maxAllowedDist * 1.5f) + 4f);
        Span<long> polyPath       = stackalloc long[64];
        diagnostics.PathQueryCount++;
        var status = query.FindPath(startRef, endRef, start, end, DtQueryNoOpFilter.Shared, polyPath, out var polyCount, polyPath.Length, pathOption);

        if (status.Failed()              ||
            status.IsPartial()           ||
            polyCount               <= 0 ||
            polyPath[polyCount - 1] != endRef)
        {
            diagnostics.PathQueryWalkableCount++;
            return false;
        }

        Span<DtStraightPath> straightPath = stackalloc DtStraightPath[64];

        if (query.FindStraightPath(start, end, polyPath, polyCount, straightPath, out var straightCount, straightPath.Length, 0).Failed() ||
            straightCount < 2)
        {
            diagnostics.PathQueryWalkableCount++;
            return false;
        }

        var pathDist = 0f;

        for (var i = 1; i < straightCount; ++i)
            pathDist += RcVec.Dist2D(straightPath[i - 1].pos, straightPath[i].pos);

        var isWalkable = pathDist <= maxAllowedDist;
        if (isWalkable)
            diagnostics.PathQueryWalkableCount++;

        return isWalkable;
    }

    #region 常量

    private const float MERGE_MAX_DELTA_Y = 1.0f;

    private const float DROP_DOWN_MIN_ISOLATED_POLY_AREA = 1.5f;

    private const int FALLBACK_EDGE_STEPS = 2;

    #endregion
}
