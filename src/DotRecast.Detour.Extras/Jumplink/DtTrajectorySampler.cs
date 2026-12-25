using System;
using DotRecast.Core.Numerics;
using DotRecast.Recast;

namespace DotRecast.Detour.Extras.Jumplink;

public class DtTrajectorySampler
{
    public static void Sample
    (
        DtJumpLinkBuilderConfig    acfg,
        RcHeightfield              heightfield,
        DtEdgeSampler              es,
        DtJumpLinkBuildDiagnostics diagnostics
    )
    {
        var nsamples = es.start.gsamples.Length;

        for (var i = 0; i < nsamples; ++i)
        {
            var ssmp = es.start.gsamples[i];

            if (!ssmp.validHeight)
                continue;

            foreach (var end in es.end)
            {
                var esmp = end.gsamples[i];

                if (!esmp.validHeight)
                    continue;

                diagnostics.TrajectoryPairCount++;
                if (!IsKinematicallyValid(acfg, ssmp.p, esmp.p, es.trajectory) ||
                    !HasClearTrajectory(acfg, heightfield, ssmp.p, esmp.p, es.trajectory, diagnostics))
                    continue;

                diagnostics.ValidTrajectoryCount++;
                ssmp.validTrajectory = true;
                esmp.validTrajectory = true;
            }
        }
    }

    public static void SampleKinematicsOnly
    (
        DtJumpLinkBuilderConfig    acfg,
        DtEdgeSampler              es,
        DtJumpLinkBuildDiagnostics diagnostics
    )
    {
        var nsamples = es.start.gsamples.Length;

        for (var i = 0; i < nsamples; ++i)
        {
            var ssmp = es.start.gsamples[i];

            if (!ssmp.validHeight)
                continue;

            foreach (var end in es.end)
            {
                var esmp = end.gsamples[i];

                if (!esmp.validHeight)
                    continue;

                diagnostics.TrajectoryPairCount++;
                if (!IsKinematicallyValid(acfg, ssmp.p, esmp.p, es.trajectory))
                    continue;

                ssmp.validTrajectory = true;
                esmp.validTrajectory = true;
            }
        }
    }

    public static bool IsKinematicallyValid
    (
        DtJumpLinkBuilderConfig acfg,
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

        return true;
    }

    public static bool HasClearTrajectory
    (
        DtJumpLinkBuilderConfig    acfg,
        RcHeightfield              solid,
        RcVec3f                    pa,
        RcVec3f                    pb,
        IDtTrajectory              tra,
        DtJumpLinkBuildDiagnostics diagnostics
    )
    {
        var dist2D   = RcVec.Dist2D(pa, pb);
        var deltaY   = pb.Y - pa.Y;
        var step     = MathF.Max(acfg.cellHeight, MathF.Min(acfg.cellSize, acfg.agentRadius * 0.5f));
        var d        = dist2D + MathF.Abs(deltaY);
        var nsamples = Math.Max(3, (int)MathF.Ceiling(d / step) + 1);
        var invSteps = 1f / (nsamples - 1);

        // 先按粗步长抽样，绝大多数被遮挡的轨迹可在前几次检测直接剪枝退出。
        for (var i = 2; i < nsamples - 1; i += 4)
        {
            var p = tra.Apply(pa, pb, i * invSteps);
            diagnostics.TrajectoryCollisionCheckCount++;

            if (RcAreas.HasSphereSolidCollision(solid, p.X, p.Y + acfg.sphereCenterY, p.Z, acfg.agentRadius))
            {
                diagnostics.CollisionRejectedTrajectoryCount++;
                return false;
            }
        }

        for (var i = 1; i < nsamples - 1; ++i)
        {
            if ((i & 3) == 2)
                continue;

            var p = tra.Apply(pa, pb, i * invSteps);
            diagnostics.TrajectoryCollisionCheckCount++;

            if (RcAreas.HasSphereSolidCollision(solid, p.X, p.Y + acfg.sphereCenterY, p.Z, acfg.agentRadius))
            {
                diagnostics.CollisionRejectedTrajectoryCount++;
                return false;
            }
        }

        return true;
    }
}
