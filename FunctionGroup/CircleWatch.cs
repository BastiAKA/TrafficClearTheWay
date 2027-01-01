using System.Collections.Generic;
using Unity.Entities;
using Unity.Mathematics;
using static ClearTheWay.Tuning;

namespace ClearTheWay
{
    /// <summary>
    /// Finds a vehicle that keeps DRIVING and gets nowhere. When the next point of its route lies
    /// inside its turning circle it can never reach it and orbits it - at speed, so no
    /// "motionless" clock in this mod or the game ever starts.
    ///
    /// Field cases: loaded tow truck 238437 circled for 187 s on a ~10 m ring right after an
    /// aborted oncoming pass, ambulance 539066 for 94 s on an empty single lane (both 2027-01-01),
    /// tow truck 2104233 for over 90 s (2026-10-17).
    ///
    /// The test is geometry, not speed: real position steps add up, and a car that covers
    /// kCircleTravel without leaving kCircleRadius around one spot cannot have done that in a
    /// straight line. Standing adds nothing, and the time limit (kCircleFrames) keeps the metres
    /// before and after a long stop from adding up to a "circle".
    ///
    /// The answer is a new start, not a new position: the lane is flagged Obsolete and the game
    /// itself finds the lane the vehicle is really on, drops the route and asks for another
    /// (CarNavigationSystem.UpdateNavigationLanes). That is the registry-safe way; writing the lane
    /// fields here is what once crashed a Burst job (see TowStuckRecovery).
    /// </summary>
    internal sealed class CircleWatch
    {
        private struct Loop
        {
            public float3 m_Anchor;
            public float3 m_LastPos;
            public float m_Travelled;
            public uint m_Since;
        }

        private readonly Dictionary<Entity, Loop> m_Loops = new Dictionary<Entity, Loop>();
        private readonly List<Entity> m_PruneScratch = new List<Entity>();

        /// <summary>
        /// Call once per tick per watched vehicle. True when it has just been caught circling;
        /// the caller then sets CarLaneFlags.Obsolete. The count starts over either way, so a
        /// vehicle that still circles is reported again after another kCircleTravel metres.
        /// </summary>
        public bool IsCircling(Entity vehicle, float3 pos, uint frame, out uint frames)
        {
            frames = 0u;
            if (!m_Loops.TryGetValue(vehicle, out Loop loop) || frame - loop.m_Since > kCircleFrames ||
                math.distancesq(loop.m_Anchor.xz, pos.xz) > kCircleRadius * kCircleRadius)
            {
                m_Loops[vehicle] = new Loop { m_Anchor = pos, m_LastPos = pos, m_Since = frame };
                return false;
            }
            float step = math.distance(loop.m_LastPos.xz, pos.xz);
            if (step <= 0f)
            {
                return false; // standing, or not this vehicle's update frame
            }
            loop.m_Travelled += step;
            loop.m_LastPos = pos;
            if (loop.m_Travelled < kCircleTravel)
            {
                m_Loops[vehicle] = loop;
                return false;
            }
            m_Loops.Remove(vehicle);
            frames = frame - loop.m_Since;
            return true;
        }

        public void Forget(Entity vehicle)
        {
            m_Loops.Remove(vehicle);
        }

        /// <summary>Slow-cadence cleanup for vehicles that despawned.</summary>
        public void Prune(EntityManager entityManager)
        {
            EntityMapPrune.PruneDead(entityManager, m_Loops, m_PruneScratch);
        }
    }
}
