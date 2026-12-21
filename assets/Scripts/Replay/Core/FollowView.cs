using System;
using System.Numerics;

namespace HillBomb3d.Replay
{
	/// <summary>
	/// Where a camera that follows a moving point stands: <see cref="Distance"/> behind the point
	/// along a horizontal heading and <see cref="Height"/> above it, looking at it. The camera looks
	/// at <see cref="Focus"/>, which eases toward the point, so sudden moves are smoothed; a move
	/// farther than <see cref="CutDistance"/> cuts to the new place at once. Y is up. Engine-free.
	/// </summary>
	public sealed class FollowView
	{
		private bool _started;

		/// <summary>Horizontal distance from the camera to the focus, m.</summary>
		public float Distance { get; set; } = 3.4f;

		/// <summary>Height of the camera above the focus, m.</summary>
		public float Height { get; set; } = 2f;

		/// <summary>How fast the focus catches up with the point, 1/s; 0 or less keeps it on the point.</summary>
		public float Rate { get; set; } = 15f;

		/// <summary>A point farther than this from the focus is a cut, not motion, m.</summary>
		public float CutDistance { get; set; } = 10f;

		/// <summary>Horizontal unit direction the camera looks along.</summary>
		public Vector3 Heading { get; private set; } = -Vector3.UnitZ;

		/// <summary>The point the camera looks at.</summary>
		public Vector3 Focus { get; private set; }

		/// <summary>Where the camera stands.</summary>
		public Vector3 Position => Focus - (Heading * Distance) + (Vector3.UnitY * Height);

		/// <summary>
		/// Starts following along the horizontal part of <paramref name="heading"/>; when that is zero,
		/// along the horizontal part of <paramref name="fallback"/>, and when that is zero too, along −Z.
		/// The next <see cref="Update"/> puts the focus on its point.
		/// </summary>
		public void Start(Vector3 heading, Vector3 fallback)
		{
			Heading = Horizontal(heading) ?? Horizontal(fallback) ?? -Vector3.UnitZ;
			_started = false;
		}

		/// <summary>The next <see cref="Update"/> puts the focus on its point instead of easing toward it.</summary>
		public void Cut()
		{
			_started = false;
		}

		/// <summary>Moves the focus toward <paramref name="point"/> over <paramref name="seconds"/>.</summary>
		public void Update(Vector3 point, double seconds)
		{
			if (!_started || Rate <= 0f || Vector3.Distance(point, Focus) > CutDistance)
			{
				Focus = point;
				_started = true;
				return;
			}

			float blend = 1f - MathF.Exp(-Rate * (float)Math.Max(seconds, 0.0));
			Focus += (point - Focus) * blend;
		}

		private static Vector3? Horizontal(Vector3 direction)
		{
			var flat = new Vector3(direction.X, 0f, direction.Z);
			float length = flat.Length();
			return length > 1e-3f ? flat / length : null;
		}
	}
}
