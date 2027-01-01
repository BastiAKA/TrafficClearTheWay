using System.Collections.Generic;
using Colossal.Mathematics;
using Game.Common;
using Game.Net;
using Game.Objects;
using Game.Pathfind;
using Game.Prefabs;
using Game.Simulation;
using Game.Tools;
using Game.Vehicles;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using CarLaneFlags = Game.Vehicles.CarLaneFlags;
using static ClearTheWay.Tuning;
using ClearTheWay.FunctionGroup.WayClearance.WayClearing;

namespace ClearTheWay.FunctionGroup.WayClearance
{
    /// <summary>
    /// The CENTRAL CHANNEL corridor for wide carriageways.
    ///
    /// A single seam pinned to the far left asks everyone on a wide road to pile into the
    /// right-hand lanes - on a packed road that means nothing can move at all. Instead the road
    /// parts around a seam in the MIDDLE: lanes left of it clear left, lanes right of it clear
    /// right, each only a little, with the offset growing toward the edges so the seam actually
    /// opens.
    ///
    /// The plan is computed from the SEGMENT rather than from a responder lane, so a convoy of
    /// ambulances all thread the same gap instead of each opening its own. It is cached per
    /// lane group because it only changes when the road is rebuilt - without the cache
    /// the full sub-lane scan ran per responder per tick and cost several ms at ~170 sirens.
    ///
    /// WHICH LANES ARE "THE CARRIAGEWAY" is the part that has to be right, because everything
    /// else is counted from it. "All car lanes of the owner with the same Invert flag" is NOT it:
    ///  - a JUNCTION owns the connection lanes of every approach, none of them flagged Invert, so
    ///    the crossing traffic counted as parallel lanes and the responder's side came out of an
    ///    arbitrary buffer index - the side changes at junctions;
    ///  - a CURVED road is split lengthwise into two halves, both owned by the same edge, so two
    ///    lanes counted as four and the "middle" seam sat between the halves.
    /// See <see cref="TryGetLaneGroup"/>.
    /// </summary>
    internal sealed class ChannelPlanner
    {
        private readonly WayClearanceContext m_Ctx;
        private EntityManager EntityManager => m_Ctx.EntityManager;
        private SimulationSystem m_SimulationSystem => m_Ctx.Simulation;



        /// <summary>Plan cache per lane group: (owner, group id, junction lane?, inverted).</summary>
        private readonly Dictionary<(Entity m_Owner, uint m_Group, bool m_Junction, bool m_Inverted), ChannelPlan> m_ChannelCache = new();
        private readonly List<(Entity m_Owner, uint m_Group, bool m_Junction, bool m_Inverted)> m_ChannelCachePrune = new();
        private readonly List<float> m_LateralSort = new List<float>(8);
        private const uint kChannelCacheTtl = 256u; // recompute a segment plan at most this often (~4s)

        /// <summary>Set while the responder threads a middle seam (or carries one through a
        /// junction): the direction (physical +1 right / -1 left) it hugs. 0 means classic
        /// single-seam mode, where the responder hugs the corridor side instead.</summary>
        private float m_ChannelHugDir;
        public float ChannelHugDir => m_ChannelHugDir;

        /// <summary>The corridor build decided the side from the road itself.</summary>
        public void SteerToward(float hug)
        {
            m_ChannelHugDir = hug;
        }

        /// <summary>The side this responder hugged last, 0 when it has none yet.</summary>
        public float HeldHug(Entity vehicle)
        {
            return m_Ctx.States.Stuck.TryGetValue(vehicle, out StuckState st) ? st.m_HeldHug : 0f;
        }

        /// <summary>Remembers the side for the next junction / road. Written only on a change,
        /// which is rare - this runs for every responder every tick.</summary>
        public void HoldHug(Entity vehicle, float hug)
        {
            if (!m_Ctx.States.Stuck.TryGetValue(vehicle, out StuckState st) || st.m_HeldHug == hug)
            {
                return;
            }
            st.m_HeldHug = hug;
            m_Ctx.States.Stuck[vehicle] = st;
        }

        /// <summary>A connection lane inside a junction, as opposed to a lane along a road.</summary>
        public static bool IsJunctionLane(Entity lane)
        {
            return Lookups.TryGetComponent(lane, out Owner owner) && Lookups.HasComponent<Game.Net.Node>(owner.m_Owner);
        }

        /// <summary>Physical direction (+1 right / -1 left) toward a same-direction lane that is
        /// EMPTY ahead of the responder, 0 when there is none. See FindFreeLaneDir.</summary>
        private float m_FreeLaneDir;
        public float FreeLaneDir => m_FreeLaneDir;

        /// <summary>
        /// Start of one responder's corridor build: clear the per-responder steering outputs, then
        /// RE-ARM a still-valid free-lane commitment from the latch.
        ///
        /// The re-arm is the point. The choice lives in the latch, not in whether this particular
        /// tick happened to run the scan - and the scan is skipped on plenty of ticks (the
        /// responder is momentarily too fast for the wide-road shapes, or its current lane sits in
        /// a junction and has no lane group to scan). Without the re-arm the committed direction
        /// silently became 0 on exactly those ticks, so the free lane stopped being preferred in
        /// the very moment the responder started rolling toward it, and the steering fell back to
        /// the seam it had already decided to abandon.
        /// </summary>
        public void BeginBuild(Entity vehicle)
        {
            m_ChannelHugDir = 0f;
            m_FreeLaneDir = 0f;
            m_Ctx.States.Stuck.TryGetValue(vehicle, out StuckState st);
            if (st.m_FreeLaneDir != 0f && m_SimulationSystem.frameIndex < st.m_FreeLaneUntilFrame)
            {
                m_FreeLaneDir = st.m_FreeLaneDir;
            }
        }

        /// <summary>
        /// THE corridor decision for one responder this tick: classic seam, central channel, or
        /// heading for a free lane. Call once per corridor build, after <see cref="BeginBuild"/>.
        ///
        /// Everything about it is built to make the choice STICK:
        ///  - a working corridor is never re-planned (the dwell is refreshed while cars are being
        ///    pushed for it), because swapping the shape under a formed Rettungsgasse tears up the
        ///    gap the queue just opened and hands the traffic contradictory push directions;
        ///  - the speed gate has a hysteresis band instead of a bare threshold;
        ///  - a free-lane choice survives ticks on which it cannot be re-scanned;
        ///  - and a desperate responder unlocks all of it again, because there the corridor has
        ///    demonstrably failed and every escape has to stay reachable.
        /// </summary>
        public CorridorShape ChooseShape(Entity vehicle, CarCurrentLane currentLane, Setting setting,
            float emergencySpeed, bool onRing, bool desperate)
        {
            uint frame = m_SimulationSystem.frameIndex;
            m_Ctx.States.Stuck.TryGetValue(vehicle, out StuckState st);
            CorridorShape held = (CorridorShape)st.m_Shape;
            // Only the WIDE-ROAD shapes are defended. Classic is the fallback - it is what every
            // cruising responder and every narrow road ends up with - and locking it would be a
            // trap: a responder that formed a classic corridor at speed keeps pushing cars while
            // it slows into the jam, so the lock would be refreshed forever and the carriageway
            // would never part around the central channel at all. Classic -> Channel is an
            // ESCALATION and must always stay available; the reverse is held by the speed
            // hysteresis below, not by this lock.
            bool locked = (held == CorridorShape.Channel || held == CorridorShape.FreeLane) &&
                          frame < st.m_ShapeUntilFrame && !desperate;
            // ONE DECISION PER ROAD. Entering a new road is where the lanes change - turn bays
            // begin at the junction approach, and that is exactly where driving past the queue on
            // an empty lane beats the corridor. So there, and only there, a working corridor is
            // allowed one fresh look. Inside a junction nothing is decided at all.
            Entity segment = Entity.Null;
            if (!IsJunctionLane(currentLane.m_Lane) && Lookups.TryGetComponent(currentLane.m_Lane, out Owner laneOwner))
            {
                segment = laneOwner.m_Owner;
            }
            if (segment != Entity.Null && segment != st.m_ShapeSegment)
            {
                locked = false;
            }

            // Neither wide-road shape applies on a roundabout ring (the ring sweep has its own,
            // inverted rule) or when the player has not asked for parallel lanes to be cleared.
            if (onRing || !setting.ClearParallelLanes)
            {
                ReleaseFreeLane(vehicle);
                return CommitShape(vehicle, CorridorShape.Classic, frame, segment);
            }

            // SPEED GATE WITH HYSTERESIS: entering a wide-road shape needs kChannelMaxSpeed,
            // leaving one needs kChannelReleaseSpeed. See kChannelReleaseSpeed for what a bare
            // threshold did at the boundary.
            float leaveSpeed = held == CorridorShape.Classic || held == CorridorShape.None
                ? kChannelMaxSpeed
                : kChannelReleaseSpeed;
            if (emergencySpeed >= leaveSpeed)
            {
                ReleaseFreeLane(vehicle);
                return CommitShape(vehicle, CorridorShape.Classic, frame, segment);
            }

            // A corridor that is actually working keeps its shape, full stop. Only a committed
            // FREE LANE keeps being scanned while locked - the scan is what refreshes its latch
            // and what gives the choice up once that lane fills.
            if (locked && held != CorridorShape.FreeLane)
            {
                // Invariant: only a FreeLane plan may steer toward a free lane. Otherwise a stale
                // latch would have the steering stage overrule a working corridor (EscalationSteering
                // treats a free lane as the one reason to leave one) while this build was parting
                // the road for a completely different gap.
                m_FreeLaneDir = 0f;
                return held;
            }

            // A genuinely free lane always wins over prying the middle open: the channel seam is
            // placed geometrically, so it would steer the responder into the packed middle right
            // next to open asphalt - and then hold it there, because a pushing channel counts as a
            // working corridor and that suppresses the very lane change that would have used the
            // free lane. FindFreeLaneDir sets, keeps or releases m_FreeLaneDir.
            FindFreeLaneDir(vehicle, currentLane);
            if (m_FreeLaneDir != 0f)
            {
                // Lean toward it while the change is still pending: the hug reuses the channel's
                // steering path, so pointing it at the free lane has the responder easing over
                // instead of into the middle of the queue.
                m_ChannelHugDir = m_FreeLaneDir;
                return CommitShape(vehicle, CorridorShape.FreeLane, frame, segment);
            }
            // Either nothing was committed, or the lane a committed plan was heading for has
            // filled up. Both mean: plan afresh, and on a wide road that is the channel.
            return CommitShape(vehicle, CorridorShape.Channel, frame, segment);
        }

        /// <summary>Records the chosen shape and (re)starts its dwell. Re-reads the state rather
        /// than taking a copy, because FindFreeLaneDir may have written the free-lane latch in
        /// between.</summary>
        private CorridorShape CommitShape(Entity vehicle, CorridorShape shape, uint frame, Entity segment)
        {
            m_Ctx.States.Stuck.TryGetValue(vehicle, out StuckState st);
            st.m_Shape = (byte)shape;
            st.m_ShapeUntilFrame = frame + kShapeCommitFrames;
            if (segment != Entity.Null)
            {
                st.m_ShapeSegment = segment;
            }
            st.m_LastSeenFrame = frame;
            m_Ctx.States.Stuck[vehicle] = st;
            return shape;
        }

        /// <summary>
        /// Keeps the current shape decision alive for another dwell. Called every tick the
        /// corridor is actually moving traffic, which is what turns the dwell from a countdown
        /// into "held for as long as the Rettungsgasse is being maintained".
        /// Works on the LIVE record: the caller's snapshot is older than the oncoming stage of
        /// the same tick, and writing it back would undo what that stage has just stored.
        /// </summary>
        public void RefreshShapeCommitment(Entity vehicle, uint frame)
        {
            if (!m_Ctx.States.Stuck.TryGetValue(vehicle, out StuckState st) || st.m_Shape == 0)
            {
                return;
            }
            st.m_ShapeUntilFrame = frame + kShapeCommitFrames;
            m_Ctx.States.Stuck[vehicle] = st;
        }

        /// <summary>Gives up a free-lane commitment outright: the responder is no longer in a
        /// state where that plan applies (too fast, on a ring, parallel clearing off).</summary>
        private void ReleaseFreeLane(Entity vehicle)
        {
            m_FreeLaneDir = 0f;
            if (!m_Ctx.States.Stuck.TryGetValue(vehicle, out StuckState st) || st.m_FreeLaneDir == 0f)
            {
                return;
            }
            st.m_FreeLaneDir = 0f;
            st.m_FreeLaneUntilFrame = 0u;
            m_Ctx.States.Stuck[vehicle] = st;
        }

        /// <summary>
        /// Is one of the segment's same-direction lanes simply EMPTY ahead of the responder? Then
        /// that lane beats any corridor: driving into free asphalt is always better than prying a
        /// seam open in the queue next to it.
        ///
        /// This exists because the channel seam is placed geometrically - in the middle of the
        /// carriageway, from the lane COUNT alone - with no notion of where the traffic actually
        /// is. On a road whose outer lane happens to be empty that steered the responder INTO the
        /// packed middle and then kept it there: the channel pushes cars every tick, so the
        /// corridor counts as "working", and a working corridor suppresses the very lane change
        /// that would have used the free lane (see EscalationSteering).
        ///
        /// Returns the physical direction toward the NEAREST such lane, preferring the kerb side
        /// on a tie (that is where an empty lane usually is, and it keeps the responder away from
        /// oncoming traffic). Lanes the vehicle may not use - forbidden, or public-transport only -
        /// do not count, so it is never lured onto a bus lane.
        ///
        /// Only called for slow responders on channel-width roads (the caller's useChannel gate),
        /// so the per-lane occupancy scan stays off the many cruising sirens.
        /// </summary>

        /// <summary>
        /// Is there a parking strip immediately beside this lane? Such a lane is permanently lined
        /// with standing cars, so "no moving traffic ahead" badly overstates how usable it is.
        /// Walks outward from the lane in the SubLane buffer and stops at the first real thing,
        /// the same shape ChannelShoulderBonus uses.
        /// </summary>
        private bool HasParkingBeside(Entity lane, Entity owner)
        {
            // Cached per lane: whether a parking strip lies alongside cannot change while the road
            // stands, but the walk below runs inside FindFreeLaneDir - once per responder per
            // corridor build, every tick. Same reasoning as the lane-width and vehicle-geometry
            // caches. Keyed by LANE (not prefab) because it is a property of this stretch of road;
            // entries for lanes that no longer exist are dropped with the channel plans.
            if (m_ParkingBeside.TryGetValue(lane, out bool cached))
            {
                return cached;
            }
            bool result = ComputeParkingBeside(lane, owner);
            m_ParkingBeside[lane] = result;
            return result;
        }

        private readonly Dictionary<Entity, bool> m_ParkingBeside = new Dictionary<Entity, bool>();

        private bool ComputeParkingBeside(Entity lane, Entity owner)
        {
            if (!Lookups.TryGetBuffer(owner, out DynamicBuffer<Game.Net.SubLane> subLanes, isReadOnly: true))
            {
                return false;
            }
            int idx = -1;
            for (int i = 0; i < subLanes.Length; i++)
            {
                if (subLanes[i].m_SubLane == lane) { idx = i; break; }
            }
            if (idx < 0)
            {
                return false;
            }
            for (int step = -1; step <= 1; step += 2)
            {
                for (int i = idx + step; i >= 0 && i < subLanes.Length; i += step)
                {
                    Entity sl = subLanes[i].m_SubLane;
                    if (sl == Entity.Null || !EntityManager.Exists(sl))
                    {
                        continue;
                    }
                    if (Lookups.HasComponent<Game.Net.ParkingLane>(sl))
                    {
                        return true;
                    }
                    // Another driving lane between us and any parking strip: that strip is no
                    // longer "beside" this lane and does not affect it.
                    if (Lookups.HasComponent<Game.Net.CarLane>(sl) &&
                        !Lookups.HasComponent<Game.Net.MasterLane>(sl))
                    {
                        break;
                    }
                }
            }
            return false;
        }

        /// <remarks>
        /// Does NOT clear <see cref="FreeLaneDir"/> up front - <see cref="BeginBuild"/> owns the
        /// reset and the re-arm. But the early exits below are NOT all alike, and treating them as
        /// one is a trap I fell into once already:
        ///
        ///  - "no lane group" / "not a channel road" is a DEFINITIVE answer. A road with fewer than
        ///    kChannelMinLanes lanes in this direction has no free lane to go to, full stop. Keeping
        ///    a commitment across such a segment carried a free-lane plan from a wide road onto a
        ///    SINGLE-LANE one (Sebastian, veh 2350571), where CorridorBuilder inverts the corridor
        ///    push for it - so the traffic on a single carriageway was parted the wrong way for a
        ///    lane that cannot exist. These release.
        ///  - "I cannot locate myself in the plan" (refPos &lt; 0, typically a junction lane) really
        ///    does mean "cannot judge from here". Releasing there made a responder abandon a lane it
        ///    had committed to every time its path crossed an intersection. This one keeps.
        ///
        /// Otherwise only a scan that actually RAN over the candidates and found nothing usable
        /// gives the choice up.
        /// </remarks>
        public float FindFreeLaneDir(Entity vehicle, CarCurrentLane currentLane)
        {
            Entity refLane = currentLane.m_Lane;
            float curvePosition = currentLane.m_CurvePosition.x;
            bool inverted = currentLane.m_CurvePosition.z < currentLane.m_CurvePosition.x;
            // Out on the oncoming side (or coming back from it) that IS the plan. No second one.
            if (m_Ctx.States.Stuck.TryGetValue(vehicle, out StuckState oncoming) &&
                (oncoming.m_OncMerging || m_SimulationSystem.frameIndex < oncoming.m_OncomingActiveUntil))
            {
                ReleaseFreeLane(vehicle);
                return 0f;
            }
            // Inside a junction there is nothing to scan: the lanes beside ours lead somewhere
            // else. Keep whatever was committed before it - see the remarks above.
            if (IsJunctionLane(refLane))
            {
                return 0f;
            }
            if (!TryGetLaneGroup(refLane, out var group))
            {
                ReleaseFreeLane(vehicle); // not a road lane we can reason about - no free lane here
                return 0f;
            }
            Entity owner = group.m_Owner;
            ChannelPlan plan = GetPlan(group);
            // m_Lanes is only ordered physical left->right once the plan is a real channel plan.
            // Definitive, not "cannot judge": this stretch of road has no second lane in our
            // direction, so there is nothing to commit to - see the remarks above.
            if (!plan.m_IsChannel)
            {
                ReleaseFreeLane(vehicle);
                return 0f;
            }
            // ...whereas this one IS "cannot judge": the road HAS a lane group, we just are not in
            // its cached list (a junction lane, or the plan predates a rebuild). Leave a latched
            // choice alone rather than dropping it at every intersection.
            int refPos = plan.m_Lanes.IndexOf(refLane);
            if (refPos < 0)
            {
                return 0f;
            }
            // Hold a choice already made. Re-deciding from scratch every pass is what made the
            // responder oscillate; while the latch runs, the same direction is kept as long as the
            // lane stays merely USABLE (a car or two), not strictly empty.
            m_Ctx.States.Stuck.TryGetValue(vehicle, out StuckState freeLatch);
            bool latched = freeLatch.m_FreeLaneDir != 0f &&
                m_SimulationSystem.frameIndex < freeLatch.m_FreeLaneUntilFrame;
            // IS THERE ANYTHING TO GET AWAY FROM? A free lane is only a plan when the responder's
            // OWN lane is actually obstructed. This test was missing altogether: the scan below
            // only ever looked at the neighbours, so a responder cruising with nothing in front
            // of it committed to "the free lane" next door (log 2026-10-17, veh 2177943: free=+1
            // at 13 m/s, no blocker, nothing pushed) - and one that had just ARRIVED on its free
            // lane found the scan empty from there, re-planned as a channel and hugged back
            // toward the queue it had left. 135 FreeLane<->Channel flips in 926 slow samples.
            // Measured exactly like the candidates (standing vehicles only, same window), with the
            // responder itself excluded BY ENTITY - the window reaches 3 m behind the curve
            // position, so it would count itself whenever it is slow. Not "subtract one if slow":
            // refLane is not always the lane the responder sits in, and there the subtraction
            // would hide a real blocker.
            int ownAhead = StandingAhead(group, plan, refPos, curvePosition, inverted, vehicle);
            if (ownAhead <= 0)
            {
                // Own lane clear: nothing to plan. If a commitment was running it has done its job
                // (the responder is on free asphalt, or the queue drove off) - end it, and hold
                // off a new one for a while so the lane it came from cannot lure it straight back.
                m_FreeLaneDir = 0f;
                if (freeLatch.m_FreeLaneDir != 0f)
                {
                    freeLatch.m_FreeLaneDir = 0f;
                    freeLatch.m_FreeLaneUntilFrame = 0u;
                    freeLatch.m_FreeLaneBlockUntil = m_SimulationSystem.frameIndex + kFreeLaneRecommitFrames;
                    m_Ctx.States.Stuck[vehicle] = freeLatch;
                }
                return 0f;
            }
            if (!latched && m_SimulationSystem.frameIndex < freeLatch.m_FreeLaneBlockUntil)
            {
                return 0f; // a plan ended here moments ago - see kFreeLaneRecommitFrames
            }
            CarFlags carFlags = Lookups.TryGetComponent(vehicle, out Car vehicleCar)
                ? vehicleCar.m_Flags
                : default;
            // SCAN ORDER IS THE COMMITMENT. Relaxing the acceptance threshold for the held
            // direction (below) does nothing on its own if a lane on the OTHER side is simply
            // reached first - and under the plain nearest-first order it usually is. Field case
            // veh 2350532: committed free=-1, then a kerb lane briefly emptied and the very next
            // pass returned +1; the corridor hug jumped with it and the responder swung from
            // lanePos -5.8 to +4.9 within seconds while going nowhere. So while a choice is
            // latched, that DIRECTION gets first refusal across the whole segment, and only if no
            // lane on it is usable at all is the other side looked at.
            // Unlatched the old rule stands: nearest first, kerb side (+1 physical right in
            // right-hand traffic) on a tie - that is where an empty lane usually is, and it keeps
            // the responder away from oncoming traffic.
            float kerbDir = m_Ctx.CityConfiguration.leftHandTraffic ? -1f : 1f;
            // Right before its own turn the responder must not START a run to the far side of the
            // road: it would only have to come all the way back. A run already under way is kept.
            float turnAwayDir = 0f;
            if (!latched)
            {
                int turn = m_Ctx.LaneChange.GetUpcomingTurn(vehicle, currentLane, out float turnDistance);
                turnAwayDir = turnDistance <= kTurnApproachDist ? -turn : 0f;
            }
            int reach = plan.m_Lanes.Count - 1;
            for (int c = 0; c < reach * 2; c++)
            {
                float dir;
                int d;
                if (latched)
                {
                    bool heldSide = c < reach;
                    dir = heldSide ? freeLatch.m_FreeLaneDir : -freeLatch.m_FreeLaneDir;
                    d = (heldSide ? c : c - reach) + 1;
                }
                else
                {
                    d = c / 2 + 1;
                    dir = (c % 2 == 0) ? kerbDir : -kerbDir;
                }
                if (turnAwayDir != 0f && dir == turnAwayDir)
                {
                    continue;
                }
                int candidatePos = refPos + (int)(dir * d);
                if (candidatePos < 0 || candidatePos >= plan.m_Lanes.Count)
                {
                    continue;
                }
                Entity candidate = plan.m_Lanes[candidatePos];
                if (!EntityManager.Exists(candidate) ||
                    !Lookups.TryGetComponent(candidate, out Game.Net.CarLane candidateCarLane))
                {
                    continue;
                }
                Game.Net.CarLaneFlags flags = candidateCarLane.m_Flags;
                if ((flags & Game.Net.CarLaneFlags.Forbidden) != 0 ||
                    ((flags & Game.Net.CarLaneFlags.PublicOnly) != 0 && (carFlags & CarFlags.UsePublicTransportLanes) == 0))
                {
                    continue;
                }
                // Committing needs an empty lane; KEEPING the latched one tolerates a little
                // traffic, so the decision cannot flip with every car that enters it.
                // A lane with a PARKING strip alongside is not the escape it looks like:
                // parked cars stand there permanently, and the responder ends up threading
                // between them and the queue instead of getting past (Sebastian). Vehicles
                // that are merely ROLLING do not count as blocking - see kFreeLaneFlowSpeed.
                if (HasParkingBeside(candidate, owner))
                {
                    continue;
                }
                int ahead = StandingAhead(group, plan, candidatePos, curvePosition, inverted, Entity.Null);
                bool usable = latched && dir == freeLatch.m_FreeLaneDir
                    ? ahead <= kFreeLaneReleaseVehicles
                    : ahead == 0;
                if (usable)
                {
                    freeLatch.m_FreeLaneDir = dir;
                    freeLatch.m_FreeLaneUntilFrame = m_SimulationSystem.frameIndex + kFreeLaneLatchFrames;
                    m_Ctx.States.Stuck[vehicle] = freeLatch;
                    m_FreeLaneDir = dir;
                    // Lean toward the free lane while the change is still pending: the hug
                    // reuses the channel's own steering path, so pointing it at the free lane
                    // has the responder easing over instead of into the middle of the queue.
                    m_ChannelHugDir = dir;
                    return dir;
                }
            }
            // The scan ran over every candidate lane of this segment and none of them is usable -
            // not even under the relaxed rule a latched choice gets. THAT is what releases the
            // commitment, and the only thing that does.
            m_FreeLaneDir = 0f;
            if (freeLatch.m_FreeLaneDir != 0f)
            {
                freeLatch.m_FreeLaneDir = 0f;
                freeLatch.m_FreeLaneUntilFrame = 0u;
                m_Ctx.States.Stuck[vehicle] = freeLatch;
            }
            return 0f;
        }

        /// <summary>
        /// Standing vehicles within kFreeLaneClearMeters ahead on lane <paramref name="pos"/> of
        /// the plan, looking past the middle of a curved road into its second half. Without that a
        /// lane counted as free because OUR half of it was, with the queue starting right behind
        /// the split - and the free-lane plan collapsed the moment the responder got there.
        /// </summary>
        private int StandingAhead(in (Entity m_Owner, uint m_Group, bool m_Junction, bool m_Inverted) group, ChannelPlan plan, int pos,
            float curvePosition, bool inverted, Entity exclude)
        {
            Entity lane = plan.m_Lanes[pos];
            int count = m_Ctx.Geometry.LaneVehiclesAhead(lane, curvePosition, inverted, kFreeLaneFlowSpeed, kFreeLaneClearMeters, exclude);
            // Lane curves run in travel direction, road segments in edge direction: 0 then 2 for
            // the normal lanes, 2 then 0 for the inverted ones. An unsplit road is segment 0 only.
            uint lastSegment = group.m_Inverted ? 0u : 2u;
            if (inverted || group.m_Group >> 8 == lastSegment || !Lookups.TryGetComponent(lane, out Curve curve))
            {
                return count;
            }
            float remaining = curve.m_Length * (1f - curvePosition);
            if (remaining >= kFreeLaneClearMeters)
            {
                return count;
            }
            ChannelPlan next = GetPlan((group.m_Owner, (lastSegment << 8) | (group.m_Group & 0xFFu), false, group.m_Inverted));
            if (!next.m_IsChannel || next.m_Lanes.Count != plan.m_Lanes.Count ||
                !Lookups.TryGetComponent(next.m_Lanes[pos], out Curve nextCurve))
            {
                return count;
            }
            // A negative start position puts the remaining metres of this half in front of it.
            float start = -remaining / math.max(1f, nextCurve.m_Length);
            return count + m_Ctx.Geometry.LaneVehiclesAhead(next.m_Lanes[pos], start, false, kFreeLaneFlowSpeed, kFreeLaneClearMeters, exclude);
        }

        /// <summary>Drops cached plans for segments no responder has driven for a while. The TTL
        /// inside GetChannelPlan handles road edits; this just bounds the cache.</summary>
        public void Prune(uint frame)
        {
            if (m_ChannelCache.Count == 0)
            {
                return;
            }
            m_ChannelCachePrune.Clear();
            foreach (var entry in m_ChannelCache)
            {
                if (frame - entry.Value.m_Frame > 2048u)
                {
                    m_ChannelCachePrune.Add(entry.Key);
                }
            }
            for (int i = 0; i < m_ChannelCachePrune.Count; i++)
            {
                m_ChannelCache.Remove(m_ChannelCachePrune[i]);
            }
            m_ChannelCachePrune.Clear();
            // The parking-strip answers are keyed by lane and have no TTL of their own - a lane
            // that was rebuilt or deleted would otherwise sit here for the rest of the session.
            EntityMapPrune.PruneDead(EntityManager, m_ParkingBeside, m_ParkingPrune);
        }

        private readonly List<Entity> m_ParkingPrune = new List<Entity>();
        public ChannelPlanner(WayClearanceContext ctx)
        {
            m_Ctx = ctx;
        }

        /// <summary>
        /// Central-channel corridor (>= kChannelMinLanes lanes side by side): the road parts
        /// around a seam in the MIDDLE. Lanes left of it clear physically left, lanes right of it
        /// clear right, with the offset growing toward the edges (graduated cascade) so the seam
        /// opens even when the road is packed solid. The seam belongs to the ROAD, not to the
        /// responder's lane, so a cluster of ambulances shares one corridor.
        ///
        /// <paramref name="wholeCarriageway"/> = false is the light version for a fast responder
        /// or the far field: only the two rows at the seam, by the ordinary distance - or, when the
        /// responder's lane does not touch the seam, just its own row, by that row's full offset,
        /// so it passes on the seam side of it. SAME directions as the full one - that is the point.
        /// It used to be a different corridor (gap left of the responder's own lane), so every
        /// car was first sent one way and then, as the responder slowed or came closer, the other.
        ///
        /// <paramref name="hug"/> goes in as the side the responder comes from and out as the side
        /// it threads the seam on here. Returns false when there is no second lane - the caller
        /// falls back to the classic seam.
        /// </summary>
        public bool AddCentralChannel(Entity refLane, float minPos, bool inverted, float startOffset, bool wholeCarriageway, ref float hug)
        {
            ChannelPlan plan = GetChannelPlan(refLane);
            if (plan == null || !plan.m_IsChannel)
            {
                return false;
            }
            int refPos = plan.m_Lanes.IndexOf(refLane); // -1 for a master lane: lane not chosen yet
            HoldSeam(plan, refPos, hug);
            bool all = wholeCarriageway || refPos < 0;
            bool atSeam = refPos == plan.m_Seam || refPos == plan.m_Seam + 1;
            for (int p = 0; p < plan.m_Lanes.Count; p++)
            {
                Entity lane = plan.m_Lanes[p];
                if (!all && p != refPos && !(atSeam && (p == plan.m_Seam || p == plan.m_Seam + 1)))
                {
                    continue;
                }
                if (!EntityManager.Exists(lane))
                {
                    continue; // stale cached lane (road rebuilt) - skip until the TTL refresh
                }
                m_Ctx.Corridor.AddCorridorLane(lane, minPos, plan.m_PushDir[p], inverted, startOffset,
                    onPath: all || p == refPos, pushMeters: wholeCarriageway || (!all && !atSeam) ? plan.m_PushMeters[p] : 0f);
            }
            if (refPos >= 0)
            {
                // Thread the seam: physical right if left of it, else left.
                hug = refPos <= plan.m_Seam ? 1f : -1f;
            }
            return true;
        }

        /// <summary>
        /// Keeps the seam where it is while responders are using this road, and places it when the
        /// first one arrives. An even lane count has exactly one middle. An odd one has two
        /// equally central gaps, and there the responder's own line decides: a turn bay added on
        /// the left moves every lane one place to the right, and a seam counted from the edge
        /// would jump over the responder right at the junction approach.
        /// </summary>
        private void HoldSeam(ChannelPlan plan, int refPos, float hug)
        {
            uint frame = m_SimulationSystem.frameIndex;
            if (plan.m_SeamUsedFrame == 0u || frame - plan.m_SeamUsedFrame > kSeamHoldFrames)
            {
                int seam = DefaultSeam(plan.m_Lanes.Count);
                if (refPos >= 0 && hug != 0f)
                {
                    int carried = hug > 0f ? refPos : refPos - 1;
                    if (IsCentralSeam(carried, plan.m_Lanes.Count))
                    {
                        seam = carried;
                    }
                }
                if (seam != plan.m_Seam)
                {
                    PlaceSeam(plan, seam);
                }
            }
            if (refPos >= 0)
            {
                plan.m_SeamUsedFrame = frame; // a master lane only previews the seam, it does not claim it
            }
        }

        /// <summary>The middle gap; of two equally central ones the corridor side (left in
        /// right-hand traffic), which on three lanes is the textbook "left lane left, everyone
        /// else right" and the same gap the classic seam opens.</summary>
        private int DefaultSeam(int lanes)
        {
            return m_Ctx.CityConfiguration.leftHandTraffic ? (lanes - 1) / 2 : lanes / 2 - 1;
        }

        private static bool IsCentralSeam(int seam, int lanes)
        {
            return seam >= lanes / 2 - 1 && seam <= (lanes - 1) / 2;
        }

        /// <summary>Gives every lane its direction away from the seam and its graduated offset.</summary>
        private static void PlaceSeam(ChannelPlan plan, int seam)
        {
            plan.m_Seam = seam;
            plan.m_PushDir.Clear();
            plan.m_PushMeters.Clear();
            int n = plan.m_Lanes.Count;
            for (int p = 0; p < n; p++)
            {
                bool leftOfSeam = p <= seam;
                int d = leftOfSeam ? seam - p : p - (seam + 1);
                float meters = kChannelBaseMeters + kChannelStepMeters * d;
                // The outermost lane on each side may reach onto a shoulder/parking strip when
                // one is there - the AI never treats a parked car as a hard blocker, so the
                // extra room is safe to use and spreads the pack further.
                if (p == 0)
                {
                    meters += plan.m_LeftShoulder;
                }
                else if (p == n - 1)
                {
                    meters += plan.m_RightShoulder;
                }
                plan.m_PushDir.Add(leftOfSeam ? -1f : 1f); // physical left / right (positive lanePos = right)
                plan.m_PushMeters.Add(meters);
            }
        }

        /// <summary>
        /// Which lanes belong together? Along a road: the same carriageway of the same lengthwise
        /// half (m_CarriagewayGroup carries both). In a junction: the same slave group, i.e. the
        /// parallel lanes of ONE movement; a single connection lane has no group and no plan.
        /// Driveway connections are nobody's neighbour.
        /// </summary>
        private static bool TryGetLaneGroup(Entity lane, out (Entity m_Owner, uint m_Group, bool m_Junction, bool m_Inverted) group)
        {
            group = default;
            if (!Lookups.TryGetComponent(lane, out Owner owner) ||
                !Lookups.TryGetComponent(lane, out Game.Net.CarLane carLane) ||
                (carLane.m_Flags & Game.Net.CarLaneFlags.SideConnection) != 0)
            {
                return false;
            }
            bool inverted = (carLane.m_Flags & Game.Net.CarLaneFlags.Invert) != 0;
            if (Lookups.HasComponent<EdgeLane>(lane))
            {
                group = (owner.m_Owner, carLane.m_CarriagewayGroup, false, inverted);
                return true;
            }
            if (Lookups.TryGetComponent(lane, out SlaveLane slave))
            {
                group = (owner.m_Owner, slave.m_Group, true, inverted);
                return true;
            }
            if (Lookups.TryGetComponent(lane, out MasterLane master))
            {
                group = (owner.m_Owner, master.m_Group, true, inverted);
                return true;
            }
            return false;
        }

        /// <summary>The plan for the lanes running beside <paramref name="refLane"/>, or null when
        /// it does not belong to any lane group.</summary>
        public ChannelPlan GetChannelPlan(Entity refLane)
        {
            return TryGetLaneGroup(refLane, out var group) ? GetPlan(group) : null;
        }

        /// <summary>Cached plan; recomputed at most once per kChannelCacheTtl frames. Shared by
        /// every responder on the road, which is what makes the channel affordable (the SubLane
        /// scan used to run per responder per tick).</summary>
        private ChannelPlan GetPlan(in (Entity m_Owner, uint m_Group, bool m_Junction, bool m_Inverted) group)
        {
            uint frame = m_SimulationSystem.frameIndex;
            if (m_ChannelCache.TryGetValue(group, out ChannelPlan plan) && frame - plan.m_Frame < kChannelCacheTtl)
            {
                return plan;
            }
            if (plan == null)
            {
                plan = new ChannelPlan();
                m_ChannelCache[group] = plan;
            }
            ComputeChannelPlan(group, plan, frame);
            return plan;
        }

        /// <summary>Fill (or refresh) a plan: collect the group's lanes, order them physical
        /// left->right, and put the seam back where it was (or in the middle).</summary>
        private void ComputeChannelPlan(in (Entity m_Owner, uint m_Group, bool m_Junction, bool m_Inverted) group, ChannelPlan plan, uint frame)
        {
            plan.m_Frame = frame;
            plan.m_IsChannel = false;
            plan.m_Lanes.Clear();
            if (!Lookups.TryGetBuffer(group.m_Owner, out DynamicBuffer<Game.Net.SubLane> subLanes, isReadOnly: true))
            {
                return;
            }
            for (int i = 0; i < subLanes.Length; i++)
            {
                Entity sl = subLanes[i].m_SubLane;
                if (Lookups.HasComponent<MasterLane>(sl) ||
                    !TryGetLaneGroup(sl, out var slGroup) || !slGroup.Equals(group) ||
                    !CarriesCars(sl))
                {
                    continue;
                }
                plan.m_Lanes.Add(sl);
            }
            int n = plan.m_Lanes.Count;
            if (n < kChannelMinLanes || !SortLeftToRight(plan.m_Lanes))
            {
                return; // narrow road
            }
            plan.m_LeftShoulder = 0f;
            plan.m_RightShoulder = 0f;
            if (!group.m_Junction)
            {
                plan.m_LeftShoulder = ChannelShoulderBonus(subLanes, plan.m_Lanes[0], group.m_Inverted, travelLeftSide: true);
                plan.m_RightShoulder = ChannelShoulderBonus(subLanes, plan.m_Lanes[n - 1], group.m_Inverted, travelLeftSide: false);
            }
            PlaceSeam(plan, IsCentralSeam(plan.m_Seam, n) ? plan.m_Seam : DefaultSeam(n));
            plan.m_IsChannel = true;
        }

        /// <summary>A bicycle lane is a CarLane too, but no car ever clears onto or off it.</summary>
        private static bool CarriesCars(Entity lane)
        {
            return !Lookups.TryGetComponent(lane, out PrefabRef prefabRef) ||
                !Lookups.TryGetComponent(prefabRef.m_Prefab, out CarLaneData laneData) ||
                (laneData.m_RoadTypes & RoadTypes.Car) != 0;
        }

        /// <summary>Orders lanes physical left->right of travel by where they actually lie. Lane
        /// curves always run in travel direction, so this needs no buffer-order assumption and
        /// works for roads and junction movements alike.</summary>
        private bool SortLeftToRight(List<Entity> lanes)
        {
            if (!Lookups.TryGetComponent(lanes[0], out Curve axis))
            {
                return false;
            }
            float2 origin = MathUtils.Position(axis.m_Bezier, 0.5f).xz;
            float2 right = MathUtils.Right(math.normalizesafe(MathUtils.Tangent(axis.m_Bezier, 0.5f).xz));
            m_LateralSort.Clear();
            for (int i = 0; i < lanes.Count; i++)
            {
                Entity lane = lanes[i];
                if (!Lookups.TryGetComponent(lane, out Curve curve))
                {
                    return false;
                }
                float lateral = math.dot(MathUtils.Position(curve.m_Bezier, 0.5f).xz - origin, right);
                m_LateralSort.Add(lateral);
                int j = i;
                for (; j > 0 && m_LateralSort[j - 1] > lateral; j--)
                {
                    m_LateralSort[j] = m_LateralSort[j - 1];
                    lanes[j] = lanes[j - 1];
                }
                m_LateralSort[j] = lateral;
                lanes[j] = lane;
            }
            return true;
        }

        /// <summary>
        /// Extra offset (m) the outermost channel lane may take by reaching onto an adjacent
        /// shoulder / parking strip, if one exists on that physical side. Uses the parking
        /// lane's own width as the available room (capped). Returns 0 when there is no shoulder
        /// there, so a car is never nudged off a road that has none.
        /// </summary>
        public float ChannelShoulderBonus(DynamicBuffer<Game.Net.SubLane> subLanes, Entity outerCarLane, bool laneInverted, bool travelLeftSide)
        {
            int outerIdx = -1;
            for (int i = 0; i < subLanes.Length; i++)
            {
                if (subLanes[i].m_SubLane == outerCarLane) { outerIdx = i; break; }
            }
            if (outerIdx < 0)
            {
                return 0f;
            }
            // travelLeftSide is signed in TRAVEL terms; sublane indices run in the EDGE frame with
            // physical-left at the lower index. Converting between the two is the !laneInverted
            // term here, and it must appear exactly ONCE. Do NOT copy these two lines to a caller
            // that has already converted its side to physical - LateralRoom.Measure did, the two
            // Invert factors cancelled, and the walk ran to the wrong side of every inverted lane.
            bool leftIsLower = !laneInverted;
            int step = (travelLeftSide == leftIsLower) ? -1 : 1;
            for (int i = outerIdx + step; i >= 0 && i < subLanes.Length; i += step)
            {
                Entity sl = subLanes[i].m_SubLane;
                if (!EntityManager.Exists(sl))
                {
                    continue;
                }
                if (Lookups.HasComponent<Game.Net.ParkingLane>(sl) && Lookups.HasComponent<Curve>(sl))
                {
                    // Use half the strip's width - enough to visibly reach onto it without
                    // planting the car on the far kerb - capped.
                    return math.min(m_Ctx.PrefabGeometry.LaneWidth(sl) * 0.5f, kChannelShoulderCap);
                }
                // Stop at the first same-direction car lane: the shoulder must be immediately
                // outside the outermost car lane, not across another driving lane.
                if (Lookups.HasComponent<Game.Net.CarLane>(sl) && !Lookups.HasComponent<MasterLane>(sl))
                {
                    break;
                }
            }
            return 0f;
        }
    }
}
