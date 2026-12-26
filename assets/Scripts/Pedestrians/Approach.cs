using System;
using System.Numerics;

namespace HillBomb3d.Pedestrians
{
	/// <summary>
	/// How a skateboarder who keeps the present course passes a pedestrian, seen from above.
	/// Engine-free.
	/// </summary>
	public readonly struct Approach
	{
		/// <summary>A slower skateboarder frightens nobody, m/s.</summary>
		public const float MinSpeed = 2.0f;

		/// <summary>A skateboarder who passes closer than this is a danger, m between the two middles.</summary>
		public const float DangerDistance = 2.0f;

		private Approach(float speed, float time, float offset, Vector2 right)
		{
			Speed = speed;
			Time = time;
			Offset = offset;
			Right = right;
		}

		/// <summary>Speed of the skateboarder, m/s.</summary>
		public float Speed { get; }

		/// <summary>Time until the skateboarder is level with the pedestrian, s; negative after that.</summary>
		public float Time { get; }

		/// <summary>Distance of the pedestrian to the right of the skateboarder's course, m; negative on the left.</summary>
		public float Offset { get; }

		/// <summary>Direction to the right of the skateboarder's course.</summary>
		public Vector2 Right { get; }

		/// <summary>Computes the approach from positions and the velocity on the ground plane, (x, z) of the world.</summary>
		public static Approach Of(Vector2 rider, Vector2 velocity, Vector2 pedestrian)
		{
			float speed = velocity.Length();
			if (speed < 0.01f)
			{
				return new Approach(0.0f, float.PositiveInfinity, 0.0f, Vector2.UnitX);
			}

			Vector2 forward = velocity / speed;

			// To the right as seen by someone who looks forward: with y up, x to the right means -z ahead.
			var right = new Vector2(-forward.Y, forward.X);
			Vector2 toPedestrian = pedestrian - rider;
			return new Approach(speed, Vector2.Dot(toPedestrian, forward) / speed, Vector2.Dot(toPedestrian, right), right);
		}

		/// <summary>Whether the skateboarder will pass within <paramref name="distance"/> metres in the next <paramref name="time"/> seconds.</summary>
		public bool PassesWithin(float distance, float time)
		{
			return Speed >= MinSpeed && Time > 0.0f && Time < time && MathF.Abs(Offset) < distance;
		}
	}
}
