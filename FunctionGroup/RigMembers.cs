using System.Collections.Generic;
using Game.Vehicles;
using Unity.Entities;

namespace ClearTheWay
{
    /// <summary>
    /// A rig's parts as a plain copy. Use this whenever the loop over them changes entities
    /// (AddComponent, RemoveComponent, delete): each of those is a structural change, and a
    /// DynamicBuffer taken before one may point into another entity's memory after it.
    /// </summary>
    internal static class RigMembers
    {
        /// <summary>Fills <paramref name="members"/> with the vehicle's LayoutElement entries
        /// (including the vehicle itself); empty when it has none.</summary>
        public static void Copy(Entity vehicle, List<Entity> members)
        {
            members.Clear();
            if (!Lookups.TryGetBuffer(vehicle, out DynamicBuffer<LayoutElement> layout, isReadOnly: true))
            {
                return;
            }
            for (int i = 0; i < layout.Length; i++)
            {
                members.Add(layout[i].m_Vehicle);
            }
        }
    }
}
