using System;
using DotRecast.Core.Numerics;

namespace DotRecast.Detour.Extras.Jumplink;

public class DtEdgeSamplerFactory
{
    public static DtEdgeSampler Get
    (
        DtJumpLinkBuilderConfig acfg,
        DtJumpLinkType          type,
        DtJumpEdge              edge
    )
    {
        var trajectory = type.Bit switch
        {
            DtJumpLinkType.EDGE_JUMP_BIT       => new DtBallisticTrajectory(acfg.verticalSpeed, acfg.gravity),
            DtJumpLinkType.EDGE_CLIMB_UP_BIT   => new DtBallisticTrajectory(acfg.verticalSpeed, acfg.gravity),
            DtJumpLinkType.EDGE_CLIMB_DOWN_BIT => new DtBallisticTrajectory(0,                  acfg.gravity),
            _                                  => throw new ArgumentException("Unsupported jump type " + type)
        };

        var es = new DtEdgeSampler(edge, trajectory)
        {
            start =
            {
                height = acfg.agentClimb * 2
            }
        };

        var offset = new RcVec3f();
        Trans2D(ref offset, es.az, es.ay, new RcVec2f(acfg.startDistance, -acfg.agentClimb));
        Vadd(ref es.start.p, edge.sp, offset);
        Vadd(ref es.start.q, edge.sq, offset);

        var minDist  = acfg.minScanDistance;
        var dx       = MathF.Max(acfg.cellSize, acfg.endDistance - minDist);
        var cs       = acfg.cellSize;
        var nsamples = Math.Max(2, (int)MathF.Ceiling(dx / cs));

        es.end.EnsureCapacity(nsamples);

        for (var j = 0; j < nsamples; ++j)
        {
            var v  = j / (float)(nsamples - 1);
            var ox = minDist + (dx * v);
            Trans2D(ref offset, es.az, es.ay, new RcVec2f(ox, acfg.minHeight));
            var end = new DtGroundSegment
            {
                height = acfg.heightRange
            };
            Vadd(ref end.p, edge.sp, offset);
            Vadd(ref end.q, edge.sq, offset);
            es.end.Add(end);
        }

        return es;
    }

    private static void Vadd
    (
        ref RcVec3f dest,
        RcVec3f     v1,
        RcVec3f     v2
    )
    {
        dest.X = v1.X + v2.X;
        dest.Y = v1.Y + v2.Y;
        dest.Z = v1.Z + v2.Z;
    }

    private static void Trans2D
    (
        ref RcVec3f dst,
        RcVec3f     ax,
        RcVec3f     ay,
        RcVec2f     pt
    )
    {
        dst.X = (ax.X * pt.X) + (ay.X * pt.Y);
        dst.Y = (ax.Y * pt.X) + (ay.Y * pt.Y);
        dst.Z = (ax.Z * pt.X) + (ay.Z * pt.Y);
    }
}
