using System;
using System.Numerics;

namespace HillBomb3d.Pedestrians
{
	/// <summary>A body that runs into a pedestrian: the skateboarder, a car or a loose obstacle. Engine-free.</summary>
	public readonly struct Strike
	{
		/// <summary>Share of the closing speed at which the pedestrian leaves the striker.</summary>
		public const float Bounce = 0.1f;

		// Radius of gyration of each body of the ragdoll about its own middle, m.
		private const float BodyRadius = 0.1f;

		public Strike(Vector3 point, Vector3 normal, Vector3 velocity, float mass)
		{
			Point = point;
			Normal = normal;
			Velocity = velocity;
			Mass = mass;
		}

		/// <summary>Where the pedestrian is hit, in world space.</summary>
		public Vector3 Point { get; }

		/// <summary>Direction of the force on the pedestrian, of unit length.</summary>
		public Vector3 Normal { get; }

		/// <summary>Velocity of the striker at the point, before the hit, m/s.</summary>
		public Vector3 Velocity { get; }

		/// <summary>Mass of the striker, kg; infinite for one that the hit does not slow down, such as a car.</summary>
		public float Mass { get; }

		/// <summary>
		/// Speed that the hit gives to a pedestrian who stands still and does not turn, m/s; 0 if the
		/// striker does not move toward the pedestrian, who has walked into it.
		/// </summary>
		public float Shove(float pedestrianMass)
		{
			return MathF.Max(Vector3.Dot(Velocity, Normal), 0.0f) / (1.0f + (pedestrianMass / Mass));
		}

		/// <summary>
		/// Computes how the ragdoll's bodies move right after the hit. The hit takes one step, in which
		/// the joints do not give: the bodies, at <paramref name="positions"/> and moving with
		/// <paramref name="before"/>, take the impulse as one rigid body. So a hit at the chest throws the
		/// pedestrian back and one at the legs sweeps them away.
		/// </summary>
		/// <param name="velocities">Receives the velocity of each body, m/s.</param>
		/// <returns>Angular velocity of all bodies, rad/s.</returns>
		public Vector3 Launch(ReadOnlySpan<Vector3> positions, ReadOnlySpan<float> masses, Vector3 before, Span<Vector3> velocities)
		{
			float mass = 0.0f;
			Vector3 centre = Vector3.Zero;
			for (int i = 0; i < positions.Length; i++)
			{
				mass += masses[i];
				centre += masses[i] * positions[i];
			}

			centre /= mass;
			velocities.Fill(before);
			float closingSpeed = Vector3.Dot(Velocity - before, Normal);
			if (closingSpeed <= 0.0f || !Matrix4x4.Invert(InertiaAbout(centre, positions, masses), out Matrix4x4 inverseInertia))
			{
				return Vector3.Zero;
			}

			// Speed per impulse at the point: off the centre of mass the pedestrian also turns.
			Vector3 arm = Point - centre;
			Vector3 spin = Vector3.TransformNormal(Vector3.Cross(arm, Normal), inverseInertia);
			float mobility = (1.0f / mass) + Vector3.Dot(Vector3.Cross(spin, arm), Normal);
			float impulse = (1.0f + Bounce) * closingSpeed / ((1.0f / Mass) + mobility);

			Vector3 angular = impulse * spin;
			for (int i = 0; i < positions.Length; i++)
			{
				velocities[i] += (impulse / mass * Normal) + Vector3.Cross(angular, positions[i] - centre);
			}

			return angular;
		}

		private static Matrix4x4 InertiaAbout(Vector3 centre, ReadOnlySpan<Vector3> positions, ReadOnlySpan<float> masses)
		{
			Matrix4x4 inertia = Matrix4x4.Identity;
			inertia.M11 = inertia.M22 = inertia.M33 = 0.0f;
			for (int i = 0; i < positions.Length; i++)
			{
				Vector3 r = positions[i] - centre;
				float around = r.LengthSquared() + (BodyRadius * BodyRadius);
				inertia.M11 += masses[i] * (around - (r.X * r.X));
				inertia.M22 += masses[i] * (around - (r.Y * r.Y));
				inertia.M33 += masses[i] * (around - (r.Z * r.Z));
				inertia.M12 -= masses[i] * r.X * r.Y;
				inertia.M13 -= masses[i] * r.X * r.Z;
				inertia.M23 -= masses[i] * r.Y * r.Z;
			}

			inertia.M21 = inertia.M12;
			inertia.M31 = inertia.M13;
			inertia.M32 = inertia.M23;
			return inertia;
		}
	}
}
