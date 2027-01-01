using Unity.Entities;
using Unity.Mathematics;

namespace ClearTheWay
{
    /// <summary>
    /// Per-responder scratch state carried across ticks: what is blocking it, how long it has
    /// been blocked, and the latches that keep each escalation stage (squeeze, overtake,
    /// oncoming pass, corridor hug, arrival stop) committed instead of flickering on and off
    /// with a noisy per-tick signal. Most of the mod's historic wobble bugs were a missing
    /// latch here.
    /// </summary>
    internal struct StuckState
    {
        public Entity m_Blocker;
        public uint m_BlockerSinceFrame;
        public uint m_SqueezeUntilFrame;
        public uint m_LastSeenFrame;
        public uint m_NextOvertakeFrame;
        public uint m_OncomingActiveUntil;
        public uint m_MergeWantSince;
        public Entity m_NearTargetEntity;   // dispatch target the near-counter refers to
        public uint m_NearTargetFrames;     // cumulative frames spent within kArriveAssistRange of it without arriving
        public float m_ArriveBestDist;      // closest the vehicle has ever gotten to that target
        public uint m_ArriveStallSince;     // frame its approach last improved (0 = not tracking yet)
        public uint m_ArriveCommitFrame;    // frame the kerb-stop was committed (0 = not committed); latches the maneuver so rolling off a junction lane cannot abort it
        public uint m_LastDefreezeFrame;    // frame we last flagged the lane Obsolete to recover a stuck-mid-change freeze (0 = never); throttles the recompute
        public float m_FreeLaneDir;         // latched free-lane choice (+1/-1 physical, 0 = none). Without the latch the choice flickers: "free" was a knife-edge test for ZERO vehicles ahead, so a single car entering the lane flipped it, the hug direction flipped with it, and the responder swung side to side instead of committing to either the free lane or the corridor.
        public uint m_FreeLaneUntilFrame;   // ...held until this frame, refreshed while the lane stays usable
        public uint m_HugUntilFrame;        // corridor hug latch: engaged until this frame (refreshed while cars are actually pushed) so the hug holds a steady line instead of flickering with the push count
        public float3 m_OncSamplePos;       // along-lane position at the last oncoming progress sample (lateral swinging does not move it)
        public uint m_OncSampleFrame;       // frame of that sample (0 = not tracking)
        public uint m_OncBlockUntil;        // no new oncoming commit until this frame - set after a stalled pass was forced to merge back
        public bool m_OncMerging;           // on the way back from the oncoming side. Held until the body is back, because "how far left am I" cannot tell a returning responder from one that merely hugs the left edge of its lane.
        public float3 m_OncStallPos;        // where the last oncoming pass stalled - a second stall at the same spot blocks far longer
        public byte m_Shape;                // committed CorridorShape: WHICH corridor this responder is running. One decision instead of three per-tick tests that could disagree - see CorridorShape.
        public uint m_ShapeUntilFrame;      // ...held until this frame. REFRESHED every tick cars are actually pushed for the corridor, so a formed Rettungsgasse is never re-planned underneath the responder; it lapses a few ticks after the corridor stops being maintained (or at once when the responder turns desperate).
        public Entity m_ShapeSegment;       // road the shape was decided on. Entering the NEXT road is the one moment a working corridor is allowed to look for a free lane again (turn bays start there); within a road the decision stands.
        public float m_HeldHug;             // side the responder last hugged (+1 right / -1 left of travel, 0 = none yet). Carried through junctions, where there is no carriageway to derive a side from, and into the next road, so the gap continues where it was.
        public uint m_ColleagueUntilFrame;  // convoy latch: "a colleague is ahead of me" held until this frame. The raw 20 m test flips as the colleague pulls away and closes up again, and with it the whole evade stage and the hug width - the same flicker the hug latch was added for.
        public uint m_BlockerNullSince;     // first frame of the current run of Null-blocker samples INSIDE a running spell (0 = blocker present). The spell only ends once this run has lasted kSpellNullGraceFrames; a single Null sample is just the gap after one passed car.
        public uint m_CorridorWorkingUntil; // "a corridor is working around me" latch for the STEERING decisions (turn lean, overtake gate). The raw push count flickers 0<->n with single cars entering and leaving the window, and the turn lean sits on the opposite side of the hug at every right turn - so each flicker swung the responder across the lane.
        public uint m_FreeLaneBlockUntil;   // no NEW free-lane commitment before this frame. Set when a commitment ends because the responder's own lane is clear (it has arrived, or the queue drove off) - without it the lane it just left looks "free" a moment later and it heads straight back.
        public float3 m_ProgressPos;        // where the current blocked spell started. The spell ends on real GROUND COVERED (kStuckProgressMeters), not on a moment of speed: in stop-and-go a creep over the old 5 m/s gate reset every escalation clock, so hard evade / desperate / the light rule almost never matured. Same lesson as kAssistProgressMeters on the recovery side.
    }
}
