using System;
using DotRecast.Core.Numerics;
using DotRecast.Recast;

namespace DotRecast.Detour.Extras.Jumplink;

public class DtTrajectorySampler
{
    public static void Sample
    (
        DtJumpLinkBuilderConfig acfg,
        RcHeightfield           heightfield,
        DtEdgeSampler           es
    )
    {
        var nsamples = es.start.gsamples.Length;

        for (var i = 0; i < nsamples; ++i)
        {
            var ssmp = es.start.gsamples[i];

            foreach (var end in es.end)
            {
                var esmp = end.gsamples[i];
                if (!ssmp.validHeight || !esmp.validHeight)
                    continue;

                if (!SampleTrajectory(acfg, heightfield, ssmp.p, esmp.p, es.trajectory))
                    continue;

                ssmp.validTrajectory = true;
                esmp.validTrajectory = true;
            }
        }
    }

    private static bool SampleTrajectory
    (
        DtJumpLinkBuilderConfig acfg,
        RcHeightfield           solid,
        RcVec3f                 pa,
        RcVec3f                 pb,
        IDtTrajectory           tra
    )
    {
        var time = tra.TimeToReach(pa, pb);
        if (time <= 0)
            return false;

        var dist2D = RcVec.Dist2D(pa, pb);
        var speed  = dist2D / time;
        if (speed < acfg.minHorizontalSpeed || speed > acfg.maxHorizontalSpeed)
            return false;

        var deltaY = pb.Y - pa.Y;

        if (deltaY                  > 0f &&
            acfg.minHorizontalSpeed > 0f &&
            acfg.gravity            > 0f)
        {
            var discriminant = (acfg.verticalSpeed * acfg.verticalSpeed) - (2f * acfg.gravity * deltaY);
            if (discriminant < 0f)
                return false;

            var riseTime = (acfg.verticalSpeed - MathF.Sqrt(discriminant)) / acfg.gravity;
            var minDist  = (acfg.minHorizontalSpeed * riseTime) + acfg.agentRadius;
            if (dist2D < minDist)
                return false;
        }

        var cs       = Math.Min(acfg.cellSize, acfg.cellHeight);
        var d        = dist2D + MathF.Abs(deltaY);
        var nsamples = Math.Max(3, 2 * (int)MathF.Ceiling(d / cs));

        for (var i = 1; i < nsamples - 1; ++i)
        {
            var u = i / (float)(nsamples - 1);
            var p = tra.Apply(pa, pb, u);
            if (RcAreas.HasSphereSolidCollision(solid, p.X, p.Y + acfg.sphereCenterY, p.Z, acfg.agentRadius))
                return false;
        }

        return true;
    }
}
