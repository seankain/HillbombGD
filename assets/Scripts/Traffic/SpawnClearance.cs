using System.Numerics;

namespace HillBomb3d.Traffic
{
	/// <summary>Whether a car may appear at a place without surprising the skateboarder. Engine-free.</summary>
	public static class SpawnClearance
	{
		/// <summary>
		/// Whether the place is at least <paramref name="minDistance"/> metres away from the player and,
		/// if both keep their velocities, the car does not come up to the player within
		/// <paramref name="minTime"/> seconds.
		/// </summary>
		/// <param name="toPlayer">From the place where the car would appear to the player, m.</param>
		public static bool IsClear(Vector3 toPlayer, Vector3 carVelocity, Vector3 playerVelocity, float minDistance, float minTime)
		{
			float distanceSquared = toPlayer.LengthSquared();
			if (distanceSquared < minDistance * minDistance)
			{
				return false;
			}

			// Closing speed × distance, so that no direction is needed at a distance of zero.
			float closing = Vector3.Dot(carVelocity - playerVelocity, toPlayer);
			return closing * minTime <= distanceSquared;
		}
	}
}
