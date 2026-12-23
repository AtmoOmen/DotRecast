using System;
using DotRecast.Core.Numerics;
using DotRecast.Recast;

namespace DotRecast.Detour.Extras.Jumplink;

public class DtTrajectorySampler
{
    public void Sample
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

        var speed = RcVec.Dist2D(pa, pb) / time;
        if (speed < acfg.minHorizontalSpeed || speed > acfg.maxHorizontalSpeed)
            return false;

        var cs            = Math.Min(acfg.cellSize, acfg.cellHeight);
        var d             = RcVec.Dist2D(pa, pb) + MathF.Abs(pa.Y - pb.Y);
        var nsamples      = Math.Max(2, 2 * (int)MathF.Ceiling(d / cs));
        var sphereCenterY = acfg.agentHeight - acfg.agentRadius;

        for (var i = 0; i < nsamples; ++i)
        {
            var u = i / (float)(nsamples - 1);
            var p = tra.Apply(pa, pb, u);
            if (HasSphereCollision(solid, p.X, p.Y + sphereCenterY, p.Z, acfg.agentRadius))
                return false;
        }

        return true;
    }

    private static bool HasSphereCollision
    (
        RcHeightfield solid,
        float         centerX,
        float         centerY,
        float         centerZ,
        float         radius
    )
    {
        var w    = solid.width;
        var h    = solid.height;
        var cs   = solid.cs;
        var ch   = solid.ch;
        var orig = solid.bmin;
        var rSq  = radius * radius;
        var minX = (int)MathF.Floor((centerX          - radius - orig.X) / cs);
        var maxX = (int)MathF.Floor((centerX + radius - orig.X)          / cs);
        var minZ = (int)MathF.Floor((centerZ          - radius - orig.Z) / cs);
        var maxZ = (int)MathF.Floor((centerZ + radius - orig.Z)          / cs);

        for (var iz = minZ; iz <= maxZ; ++iz)
        for (var ix = minX; ix <= maxX; ++ix)
        {
            var dx     = orig.X + ((ix + 0.5f) * cs) - centerX;
            var dz     = orig.Z + ((iz + 0.5f) * cs) - centerZ;
            var distSq = (dx * dx)                   + (dz * dz);

            if (distSq >= rSq)
                continue;

            if (ix < 0 || iz < 0 || ix >= w || iz >= h)
                return true;

            var halfChord = MathF.Sqrt(rSq - distSq);
            var ymin      = centerY - halfChord;
            var ymax      = centerY + halfChord;
            var spanIndex = solid.spans[ix + (iz * w)];

            while (spanIndex != 0)
            {
                ref readonly var s     = ref solid.Span(spanIndex);
                var              symin = orig.Y + (s.smin * ch);
                var              symax = orig.Y + (s.smax * ch);

                if (symax > ymin &&
                    symin < ymax)
                    return true;

                spanIndex = s.next;
            }
        }

        return false;
    }
}
