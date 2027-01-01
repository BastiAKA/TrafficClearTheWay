using System.Collections.Generic;
using Unity.Entities;

namespace ClearTheWay
{
    /// <summary>
    /// Cached central-channel plan for one group of lanes that really run SIDE BY SIDE (one
    /// carriageway of one road half, or one movement through a junction): the lanes ordered
    /// physical left-to-right, where the seam is, which side each clears to, and how far.
    ///
    /// The plan is segment-invariant - it only changes when the road is rebuilt - so it is
    /// computed once and reused across every responder and across ticks (a TTL refresh covers
    /// road edits). Without this cache the full SubLane scan ran per responder per tick and
    /// cost ~5 ms/tick at ~170 sirens.
    /// </summary>
    internal sealed class ChannelPlan
    {
        public uint m_Frame;
        public bool m_IsChannel;
        public int m_Seam = -1;               // the gap opens between lanes [seam] and [seam+1]; -1 = not placed yet
        public uint m_SeamUsedFrame;          // last frame a responder ran on this seam. While it is in use the seam never moves, so a convoy shares ONE gap - see ChannelPlanner.HoldSeam.
        public float m_LeftShoulder;          // extra metres the outermost left / right lane may take onto a parking strip
        public float m_RightShoulder;
        public readonly List<Entity> m_Lanes = new List<Entity>(8);      // physical left->right
        public readonly List<float> m_PushDir = new List<float>(8);
        public readonly List<float> m_PushMeters = new List<float>(8);
    }
}
