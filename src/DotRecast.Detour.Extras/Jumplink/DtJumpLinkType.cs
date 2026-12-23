namespace DotRecast.Detour.Extras.Jumplink;

public class DtJumpLinkType
{
    public const int EDGE_JUMP_BIT       = 1 << 0;
    public const int EDGE_CLIMB_DOWN_BIT = 1 << 1;
    public const int EDGE_JUMP_OVER_BIT  = 1 << 2;
    public const int EDGE_CLIMB_UP_BIT   = 1 << 3;

    public static readonly DtJumpLinkType EDGE_JUMP       = new(EDGE_JUMP_BIT);
    public static readonly DtJumpLinkType EDGE_CLIMB_DOWN = new(EDGE_CLIMB_DOWN_BIT);
    public static readonly DtJumpLinkType EDGE_JUMP_OVER  = new(EDGE_JUMP_OVER_BIT);
    public static readonly DtJumpLinkType EDGE_CLIMB_UP   = new(EDGE_CLIMB_UP_BIT);

    public readonly int Bit;

    private DtJumpLinkType
    (
        int bit
    ) =>
        Bit = bit;
}
