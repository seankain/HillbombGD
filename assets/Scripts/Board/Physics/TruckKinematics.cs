using System;

namespace HillBomb3d.Board.Physics
{
	/// <summary>
	/// Rolling kinematics of a skateboard with two steering trucks.
	/// </summary>
	/// <remarks>
	/// A truck's hanger pivots about an axis inclined at the pivot angle λ above the deck. When the deck
	/// tilts by φ relative to the ground the axle stays parallel to the ground and yaws by the steer
	/// angle δ, with tan δ = tan λ · sin φ (Hubbard 1979, "Lateral dynamics and stability of the
	/// skateboard"). Front and rear axles steer in opposite directions, so with both wheels rolling
	/// without slip the board follows a path of curvature
	/// κ = (tan δ_f + tan δ_r) / L = (tan λ_f + tan λ_r) · sin φ / L, where L is the wheelbase.
	/// The yaw rate is the rolling speed times κ.
	/// </remarks>
	public static class TruckKinematics
	{
		/// <summary>Steer angle of one truck's axle, in radians, for a deck tilt and pivot angle in radians.</summary>
		public static float SteerAngle(float deckTilt, float pivotAngle)
		{
			return MathF.Atan(MathF.Tan(pivotAngle) * MathF.Sin(deckTilt));
		}

		/// <summary>
		/// Path curvature in 1/m for a deck tilt in radians. Positive tilt gives positive curvature;
		/// <paramref name="pivotTangentSum"/> is tan λ_f + tan λ_r.
		/// </summary>
		public static float Curvature(float deckTilt, float pivotTangentSum, float wheelbase)
		{
			return pivotTangentSum * MathF.Sin(deckTilt) / wheelbase;
		}

		/// <summary>
		/// Deck tilt magnitude in radians that produces a curvature magnitude, the inverse of
		/// <see cref="Curvature"/>. Returns π/2 when no tilt is large enough.
		/// </summary>
		public static float DeckTiltForCurvature(float curvature, float pivotTangentSum, float wheelbase)
		{
			float sine = MathF.Abs(curvature) * wheelbase / pivotTangentSum;
			return sine >= 1f ? MathF.PI * 0.5f : MathF.Asin(sine);
		}
	}
}
