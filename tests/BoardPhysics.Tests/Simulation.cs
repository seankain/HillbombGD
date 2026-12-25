using System;
using System.Collections.Generic;

namespace HillBomb3d.Board.Physics.Tests
{
	/// <summary>One recorded grounded step.</summary>
	public readonly struct Sample
	{
		public Sample(float time, float speed, float travelYaw, float boardYaw, float deckTilt, bool skidding, RiderStance stance, bool fakie, float lateralAccel, BoardStepReport report)
		{
			Time = time;
			Speed = speed;
			TravelYaw = travelYaw;
			BoardYaw = boardYaw;
			DeckTilt = deckTilt;
			Skidding = skidding;
			Stance = stance;
			Fakie = fakie;
			LateralAccel = lateralAccel;
			Report = report;
		}

		public float Time { get; }

		public float Speed { get; }

		public float TravelYaw { get; }

		public float BoardYaw { get; }

		public float DeckTilt { get; }

		public bool Skidding { get; }

		public RiderStance Stance { get; }

		public bool Fakie { get; }

		/// <summary>Centripetal acceleration of the path, speed × turn rate of the travel direction, m/s².</summary>
		public float LateralAccel { get; }

		public BoardStepReport Report { get; }
	}

	/// <summary>Runs <see cref="SkateboardMotion"/> on a uniform plane with scripted input.</summary>
	public static class Simulation
	{
		public const float Dt = 1f / 60f;

		public static float Deg(float degrees)
		{
			return degrees * (MathF.PI / 180f);
		}

		/// <summary>Tuning without drag, rolling resistance or wobble, so a single effect can be measured.</summary>
		public static SkateboardTuning Frictionless()
		{
			SkateboardTuning tuning = SkateboardTuning.Default;
			tuning.DragPerMass = 0f;
			tuning.RollingResistance = 0f;
			tuning.WobbleMaxLateralAccel = 0f;
			return tuning;
		}

		public static SkateboardSetup Setup(float tightness = 0.5f, float bushing = 90f, float wheel = 99f)
		{
			return new SkateboardSetup(tightness, bushing, wheel, 50f, 50f, 0.40f);
		}

		/// <summary>
		/// Steps the board for <paramref name="duration"/> seconds on a plane sloping down toward +z at
		/// <paramref name="slope"/> radians.
		/// </summary>
		public static List<Sample> Run(
			SkateboardMotion motion,
			SkateboardSetup setup,
			SkateboardTuning tuning,
			float slope,
			float duration,
			Func<float, BoardInput> input,
			float dt = Dt)
		{
			var samples = new List<Sample>();
			int steps = (int)MathF.Round(duration / dt);
			for (int i = 0; i < steps; i++)
			{
				float time = i * dt;
				float previousTravel = motion.TravelYaw;

				// The plane falls along +z (yaw 0); travelling at yaw ψ is ψ to the left of the fall line.
				GroundSample ground = GroundSample.Slope(slope, -motion.TravelYaw, tuning.Gravity);
				BoardStepReport report = motion.StepGrounded(setup, tuning, input(time), ground, dt);

				float turnRate = SkateboardMotion.WrapAngle(motion.TravelYaw - previousTravel) / dt;
				samples.Add(new Sample(time + dt, motion.Speed, motion.TravelYaw, motion.BoardYaw, motion.DeckTilt, motion.Skidding, motion.Stance, motion.Fakie, motion.Speed * turnRate, report));
			}

			return samples;
		}

		public static BoardInput Steer(float steer, bool slide = false)
		{
			return new BoardInput { Steer = steer, Slide = slide };
		}

		/// <summary>The forward input held, with optional steering.</summary>
		public static BoardInput Forward(float steer = 0f, bool slide = false)
		{
			return new BoardInput { Steer = steer, Slide = slide, Forward = true };
		}
	}
}
