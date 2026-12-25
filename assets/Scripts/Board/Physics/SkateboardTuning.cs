using System;

namespace HillBomb3d.Board.Physics
{
	/// <summary>
	/// Rider, air and control parameters of <see cref="SkateboardMotion"/> that are not equipment.
	/// </summary>
	public struct SkateboardTuning
	{
		/// <summary>Gravitational acceleration, m/s².</summary>
		public float Gravity;

		/// <summary>Quadratic air drag per unit mass, ½·ρ·Cd·A / m, in 1/m.</summary>
		public float DragPerMass;

		/// <summary>Rolling resistance coefficient, dimensionless.</summary>
		public float RollingResistance;

		/// <summary>
		/// Largest body lean the rider uses to balance a turn, radians. Full steer input asks for the
		/// lateral acceleration g·tan(lean) whenever the trucks can tilt far enough to produce it.
		/// </summary>
		public float RiderMaxLean;

		/// <summary>Rolling speed the trucks steer with at or below this speed, m/s (a kick-turn pivot).</summary>
		public float MinSteerSpeed;

		/// <summary>Speed at which wobble starts on a board of medium stiffness, m/s.</summary>
		public float WobbleOnsetSpeed;

		/// <summary>Speed above the onset at which the wobble reaches full strength, m/s.</summary>
		public float WobbleRampSpeed;

		/// <summary>Amplitude of the lateral acceleration a full-strength wobble adds, m/s².</summary>
		public float WobbleMaxLateralAccel;

		/// <summary>Wobble frequency, Hz.</summary>
		public float WobbleFrequency;

		/// <summary>Angle between the nose and the direction of travel in a powerslide, radians.</summary>
		public float SlideAngle;

		/// <summary>Rate at which the rider swings the board into a powerslide, 1/s.</summary>
		public float SlideRotateRate;

		/// <summary>Rate at which the rider straightens a skidding board toward its direction of travel, 1/s.</summary>
		public float SlideRecoveryRate;

		/// <summary>Yaw rate of the travel direction from steer input in the air, rad/s.</summary>
		public float AirSteerRate;

		/// <summary>Spin rate of the board from steer input with the slide input held in the air, rad/s.</summary>
		public float AirSpinRate;

		/// <summary>Speed from which the forward input tucks instead of pushing, m/s.</summary>
		public float PushMaxSpeed;

		/// <summary>Speed one push adds, m/s.</summary>
		public float PushSpeedGain;

		/// <summary>Duration of one push, s.</summary>
		public float PushDuration;

		/// <summary>Downhill slope along the direction of travel from which the forward input tucks at any speed, radians.</summary>
		public float TuckMinSlope;

		/// <summary>Acceleration along the direction of travel while tucked, m/s².</summary>
		public float TuckAcceleration;

		/// <summary>Air drag while tucked as a share of the drag standing upright.</summary>
		public float TuckDragFactor;

		/// <summary>Steering while tucked as a share of the steering standing upright.</summary>
		public float TuckSteerFactor;

		/// <summary>Values matching the BoardController defaults: a 75 kg rider standing upright.</summary>
		public static SkateboardTuning Default => new SkateboardTuning
		{
			Gravity = 9.8f,
			DragPerMass = 0.5f * 1.225f * 1.0f * 0.5f / 75f,
			RollingResistance = 0.01f,
			RiderMaxLean = 35f * (MathF.PI / 180f),
			MinSteerSpeed = 1f,
			WobbleOnsetSpeed = 18f,
			WobbleRampSpeed = 10f,
			WobbleMaxLateralAccel = 3.5f,
			WobbleFrequency = 8f,
			SlideAngle = 75f * (MathF.PI / 180f),
			SlideRotateRate = 10f,
			SlideRecoveryRate = 6f,
			AirSteerRate = 1.5f,
			AirSpinRate = 6f,
			PushMaxSpeed = 6f,
			PushSpeedGain = 1.5f,
			PushDuration = 1f,
			TuckMinSlope = 5f * (MathF.PI / 180f),
			TuckAcceleration = 1.5f,
			TuckDragFactor = 0.7f,
			TuckSteerFactor = 0.5f,
		};
	}
}
