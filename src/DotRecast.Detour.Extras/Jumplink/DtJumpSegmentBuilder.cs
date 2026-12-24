using System;
using System.Buffers;

namespace DotRecast.Detour.Extras.Jumplink;

public class DtJumpSegmentBuilder
{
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
        var queue    = ArrayPool<int>.Shared.Rent(gridSize);

        try
        {
            Array.Fill(grid, -1, 0, gridSize);

            var region = 0;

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
                    grid[cellIndex] = region;
                    var queueTail = 0;
                    queue[queueTail++] = cellIndex;
                    Fill(es, grid, n, endCount, queue, ref queueTail, acfg.agentClimb, region);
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
            ArrayPool<int>.Shared.Return(queue);
        }
    }

    private static void Fill
    (
        DtEdgeSampler es,
        int[]         grid,
        int           n,
        int           endCount,
        int[]         queue,
        ref int       queueTail,
        float         agentClimb,
        int           region
    )
    {
        var queueHead = 0;

        while (queueHead < queueTail)
        {
            var cellIndex = queue[queueHead++];
            var i         = cellIndex % n;
            var j         = cellIndex / n;

            var p = es.end[j].gsamples[i];
            var h = p.p.Y;

            if (i < n - 1)
                AddNeighbour(es, grid, queue, ref queueTail, n, agentClimb, h, i + 1, j, region);

            if (i > 0)
                AddNeighbour(es, grid, queue, ref queueTail, n, agentClimb, h, i - 1, j, region);

            if (j < endCount - 1)
                AddNeighbour(es, grid, queue, ref queueTail, n, agentClimb, h, i, j + 1, region);

            if (j > 0)
                AddNeighbour(es, grid, queue, ref queueTail, n, agentClimb, h, i, j - 1, region);
        }
    }

    private static void AddNeighbour
    (
        DtEdgeSampler es,
        int[]         grid,
        int[]         queue,
        ref int       queueTail,
        int           n,
        float         agentClimb,
        float         h,
        int           i,
        int           j,
        int           region
    )
    {
        var cellIndex = (j * n) + i;

        if (grid[cellIndex] != -1)
            return;

        var q = es.end[j].gsamples[i];

        if (q.validTrajectory &&
            MathF.Abs(q.p.Y - h) < agentClimb)
        {
            grid[cellIndex]    = region;
            queue[queueTail++] = cellIndex;
        }
    }
}
