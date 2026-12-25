using System;

namespace HillBomb3d.Board.Physics
{
	/// <summary>Times at which the phases of the rider's ollie clip end, seconds from its start.</summary>
	public readonly struct OllieClip
	{
		public OllieClip(float popped, float tucked, float reach, float length)
		{
			Popped = popped;
			Tucked = tucked;
			Reach = reach;
			Length = length;
		}

		/// <summary>The tail is popped, and the rider rises with the board.</summary>
		public float Popped { get; }

		/// <summary>The board is level again, under folded legs.</summary>
		public float Tucked { get; }

		/// <summary>The legs begin to reach for the ground.</summary>
		public float Reach { get; }

		/// <summary>The legs are ready to take the landing.</summary>
		public float Length { get; }

		/// <summary>Time the legs need to reach for the ground, s.</summary>
		public float ReachTime => Length - Reach;
	}

	/// <summary>
	/// An ollie between the pop and the landing: the pitch of the board and the place in the rider's
	/// clip, fitted to a flight of any length.
	/// </summary>
	/// <remarks>
	/// The pop drives the trailing end of the board down to the ground, and the board takes off with its
	/// leading end up. The front foot then levels it on the way up, until the legs are folded. They stay
	/// folded until the ground is as near as the reach for it takes, so that the clip ends at the
	/// touchdown. When the flight is too short for that, all that follows the pop runs faster.
	/// </remarks>
	public sealed class OllieMotion
	{
		private const float PopTime = 0.04f;    // s, from level to the steepest pitch
		private const float MaxClipRate = 3f;   // when the ground comes before the legs are out
		private const float SettleRate = 12f;   // rad/s, the board dropping level on the ground

		// Outline of the board from the side, m, from the middle of the deck.
		private const float WheelDepth = 0.0615f; // down to the bottom of the wheels
		private const float TipDistance = 0.405f; // along to the ends of the deck
		private const float TipHeight = 0.0365f;  // up to their lower edges

		private OllieClip _clip;
		private float _peakPitch; // rad, positive with the nose up

		/// <summary>True from the pop to the landing.</summary>
		public bool Airborne { get; private set; }

		/// <summary>True when the nose was popped, by a board that rolled backward, false for the tail.</summary>
		public bool NosePopped { get; private set; }

		/// <summary>Place in the rider's clip, s.</summary>
		public float ClipTime { get; private set; }

		/// <summary>Pitch of the board against level, radians, positive with the nose up.</summary>
		public float Pitch { get; private set; }

		/// <summary>Starts an ollie.</summary>
		/// <param name="clip">The rider's clip.</param>
		/// <param name="peakPitch">Steepest pitch after the pop, radians.</param>
		/// <param name="backward">The board rolls tail first, so the nose is popped.</param>
		public void Pop(in OllieClip clip, float peakPitch, bool backward)
		{
			_clip = clip;
			_peakPitch = backward ? -peakPitch : peakPitch;
			NosePopped = backward;
			Airborne = true;
			ClipTime = 0f;
			Pitch = 0f;
		}

		/// <summary>Moves the ollie on by a step in the air.</summary>
		/// <param name="timeToGround">Time from the start of the step until the board lands, s.</param>
		/// <param name="maxPitch">Pitch at which the board would touch the ground, radians; see <see cref="MaxPitch"/>.</param>
		/// <param name="dt">Step, s.</param>
		public void StepAirborne(float timeToGround, float maxPitch, float dt)
		{
			if (!Airborne || dt <= 0f)
			{
				return;
			}

			ClipTime = MathF.Min(ClipTime + (ClipRate(timeToGround, dt) * dt), _clip.Length);

			float limit = MathF.Max(maxPitch, 0f);
			Pitch = Math.Clamp(_peakPitch * PitchShare(ClipTime), -limit, limit);
		}

		/// <summary>Ends the ollie at the touchdown.</summary>
		public void Land()
		{
			Airborne = false;
		}

		/// <summary>Lets a board that came down pitched drop level.</summary>
		public void Settle(float dt)
		{
			float change = SettleRate * MathF.Max(dt, 0f);
			Pitch = MathF.Abs(Pitch) <= change ? 0f : Pitch - MathF.CopySign(change, Pitch);
		}

		/// <summary>Back to a level board on the ground.</summary>
		public void Reset()
		{
			Airborne = false;
			NosePopped = false;
			ClipTime = 0f;
			Pitch = 0f;
		}

		/// <summary>
		/// Pitch about the middle of the deck, radians, at which the trailing wheels or the end of the
		/// deck behind them touch the ground.
		/// </summary>
		/// <param name="clearance">Height of the wheels of the level board above the ground, m.</param>
		/// <param name="axleDistance">From the middle of the deck to the trailing axle, m.</param>
		public static float MaxPitch(float clearance, float axleDistance)
		{
			return MathF.Min(
				PitchToGround(clearance, axleDistance, -WheelDepth),
				PitchToGround(clearance, TipDistance, TipHeight));
		}

		/// <summary>How fast the clip runs in the next step, 1 for its own pace, so that it ends at the touchdown.</summary>
		private float ClipRate(float timeToGround, float dt)
		{
			float clipLeft = _clip.Length - ClipTime;
			bool isShort = timeToGround < clipLeft;
			if (ClipTime < _clip.Popped || (ClipTime < _clip.Tucked && !isShort))
			{
				return 1f;
			}

			// Time to spare is spent with folded legs.
			float timeToReach = timeToGround - _clip.ReachTime;
			if (ClipTime < _clip.Reach && timeToReach >= dt && !isShort)
			{
				return (_clip.Reach - ClipTime) / timeToReach;
			}

			return MathF.Min(clipLeft / MathF.Max(timeToGround, dt), MaxClipRate);
		}

		/// <summary>Share of the steepest pitch at a time of the clip: up in the pop, back to level until the legs are folded.</summary>
		private float PitchShare(float time)
		{
			if (time < PopTime)
			{
				return MathF.Sin(0.5f * MathF.PI * time / PopTime);
			}

			float t = Math.Clamp((time - PopTime) / (_clip.Tucked - PopTime), 0f, 1f);
			return 1f - (t * t * (3f - (2f * t)));
		}

		/// <summary>
		/// Pitch at which a point of the board meets the ground: <paramref name="distance"/> behind the
		/// middle of the deck and <paramref name="height"/> above it, m.
		/// </summary>
		private static float PitchToGround(float clearance, float distance, float height)
		{
			// The point goes down by distance·sin(pitch) − height·(cos(pitch) − 1).
			float radius = MathF.Sqrt((distance * distance) + (height * height));
			float sine = Math.Clamp((clearance + WheelDepth) / radius, -1f, 1f);
			return MathF.Max(MathF.Asin(sine) + MathF.Atan2(height, distance), 0f);
		}
	}
}
