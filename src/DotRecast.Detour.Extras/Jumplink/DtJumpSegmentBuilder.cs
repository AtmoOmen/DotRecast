using System;
using System.Buffers;
using System.Collections.Generic;

namespace DotRecast.Detour.Extras.Jumplink;

public class DtJumpSegmentBuilder
{
    private readonly record struct GridCoord
    (
        int I,
        int J
    );

    public static DtJumpSegment[] Build
    (
        DtJumpLinkBuilderConfig acfg,
        DtEdgeSampler           es
    )
    {
        var n        = es.end[0].gsamples.Length;
        var endCount = es.end.Count;
        var gridSize = n * endCount;
        var grid     = ArrayPool<int>.Shared.Rent(gridSize);

        try
        {
            Array.Fill(grid, -1, 0, gridSize);

            var region = 0;
            var queue  = new Queue<GridCoord>();

            for (var j = 0; j < endCount; j++)
            for (var i = 0; i < n; i++)
            {
                var cellIndex = (j * n) + i;

                if (grid[cellIndex] != -1)
                    continue;

                var p = es.end[j].gsamples[i];

                if (!p.validTrajectory)
                    grid[cellIndex] = -2;
                else
                {
                    queue.Enqueue(new(i, j));
                    Fill(es, grid, n, endCount, queue, acfg.agentClimb, region);
                    region++;
                }
            }

            var jumpSegments = new DtJumpSegment[region];
            for (var i = 0; i < jumpSegments.Length; i++)
                jumpSegments[i] = new DtJumpSegment();

            for (var j = 0; j < endCount; j++)
            {
                var rowBase = j * n;
                var l       = 0;
                var r       = -2;

                for (var i = 0; i < n + 1; i++)
                    if (i == n || grid[rowBase + i] != r)
                    {
                        if (r                       >= 0 &&
                            jumpSegments[r].samples < l)
                        {
                            jumpSegments[r].samples       = l;
                            jumpSegments[r].startSample   = i - l;
                            jumpSegments[r].groundSegment = j;
                        }

                        if (i < n)
                            r = grid[rowBase + i];

                        l = 1;
                    }
                    else
                        l++;
            }

            return jumpSegments;
        }
        finally
        {
            ArrayPool<int>.Shared.Return(grid);
        }
    }

    private static void Fill
    (
        DtEdgeSampler    es,
        int[]            grid,
        int              n,
        int              endCount,
        Queue<GridCoord> queue,
        float            agentClimb,
        int              region
    )
    {
        while (queue.TryDequeue(out var coord))
        {
            var i         = coord.I;
            var j         = coord.J;
            var cellIndex = (j * n) + i;

            if (grid[cellIndex] != -1)
                continue;

            var p = es.end[j].gsamples[i];
            grid[cellIndex] = region;
            var h = p.p.Y;

            if (i < n - 1)
                AddNeighbour(es, queue, agentClimb, h, i + 1, j);

            if (i > 0)
                AddNeighbour(es, queue, agentClimb, h, i - 1, j);

            if (j < endCount - 1)
                AddNeighbour(es, queue, agentClimb, h, i, j + 1);

            if (j > 0)
                AddNeighbour(es, queue, agentClimb, h, i, j - 1);
        }
    }

    private static void AddNeighbour
    (
        DtEdgeSampler    es,
        Queue<GridCoord> queue,
        float            agentClimb,
        float            h,
        int              i,
        int              j
    )
    {
        var q = es.end[j].gsamples[i];

        if (q.validTrajectory &&
            MathF.Abs(q.p.Y - h) < agentClimb)
            queue.Enqueue(new(i, j));
    }
}
