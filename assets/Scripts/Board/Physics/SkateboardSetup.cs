using System;

namespace HillBomb3d.Board.Physics
{
	/// <summary>
	/// The equipment that decides how a skateboard steers, and the physical quantities derived from it.
	/// </summary>
	/// <remarks>
	/// <list type="bullet">
	/// <item><description><b>Truck tightness</b> sets the maximum deck tilt, and through the truck geometry
	/// the maximum steer angle of the axles and the minimum turn radius.</description></item>
	/// <item><description><b>Bushing hardness</b> sets how fast the deck tilts into a turn (turn-in) and how
	/// fast it springs back to centre (return). Soft bushings tilt quickly and return lazily; hard
	/// bushings tilt slowly and return quickly.</description></item>
	/// <item><description><b>Wheel hardness</b> sets the grip: the static friction coefficient that limits
	/// cornering before the wheels break loose, and the lower sliding coefficient once they do.</description></item>
	/// </list>
	/// Tighter trucks and harder bushings together also raise the speed at which speed wobble starts.
	/// Out-of-range values are clamped.
	/// </remarks>
	public readonly struct SkateboardSetup
	{
		/// <summary>Maximum deck tilt of fully loose trucks (tightness 0), in degrees.</summary>
		public const float LooseMaxDeckTiltDeg = 15f;

		/// <summary>Maximum deck tilt of fully tight trucks (tightness 1), in degrees.</summary>
		public const float TightMaxDeckTiltDeg = 5f;

		/// <summary>Softest bushing and wheel durometer, Shore A.</summary>
		public const float SoftDurometer = 78f;

		/// <summary>Hardest bushing durometer, Shore A.</summary>
		public const float HardBushingDurometer = 100f;

		/// <summary>Hardest wheel durometer, Shore A.</summary>
		public const float HardWheelDurometer = 101f;

		/// <summary>Turn-in rate of the softest bushings, 1/s (time constant 1/rate).</summary>
		public const float SoftBushingTurnInRate = 14f;

		/// <summary>Turn-in rate of the hardest bushings, 1/s.</summary>
		public const float HardBushingTurnInRate = 3f;

		/// <summary>Return-to-centre rate of the softest bushings, 1/s.</summary>
		public const float SoftBushingReturnRate = 3f;

		/// <summary>Return-to-centre rate of the hardest bushings, 1/s.</summary>
		public const float HardBushingReturnRate = 14f;

		/// <summary>Static friction coefficient of the softest wheels.</summary>
		public const float SoftWheelStaticGrip = 1.0f;

		/// <summary>Static friction coefficient of the hardest wheels.</summary>
		public const float HardWheelStaticGrip = 0.55f;

		/// <summary>Sliding friction coefficient of the softest wheels.</summary>
		public const float SoftWheelSlidingGrip = 0.85f;

		/// <summary>Sliding friction coefficient of the hardest wheels.</summary>
		public const float HardWheelSlidingGrip = 0.45f;

		/// <summary>Wheel slip angle at peak grip of the softest wheels, in degrees; sets cornering drag.</summary>
		public const float SoftWheelPeakSlipDeg = 10f;

		/// <summary>Wheel slip angle at peak grip of the hardest wheels, in degrees.</summary>
		public const float HardWheelPeakSlipDeg = 5f;

		/// <summary>
		/// A street setup: medium trucks, 90A bushings, 99A wheels, 50° pivots and a 0.40 m wheelbase.
		/// </summary>
		public static SkateboardSetup Street => new SkateboardSetup(0.5f, 90f, 99f, 50f, 50f, 0.40f);

		/// <param name="truckTightness">0 = loose, 1 = tight.</param>
		/// <param name="bushingHardness">Bushing durometer, Shore A (78–100).</param>
		/// <param name="wheelHardness">Wheel durometer, Shore A (78–101).</param>
		/// <param name="frontPivotAngleDeg">Front truck pivot axis angle above the deck, degrees.</param>
		/// <param name="rearPivotAngleDeg">Rear truck pivot axis angle above the deck, degrees.</param>
		/// <param name="wheelbase">Front to rear axle distance, metres.</param>
		public SkateboardSetup(
			float truckTightness,
			float bushingHardness,
			float wheelHardness,
			float frontPivotAngleDeg,
			float rearPivotAngleDeg,
			float wheelbase)
		{
			TruckTightness = Math.Clamp(truckTightness, 0f, 1f);
			BushingHardness = Math.Clamp(bushingHardness, SoftDurometer, HardBushingDurometer);
			WheelHardness = Math.Clamp(wheelHardness, SoftDurometer, HardWheelDurometer);
			FrontPivotAngleDeg = Math.Clamp(frontPivotAngleDeg, 1f, 85f);
			RearPivotAngleDeg = Math.Clamp(rearPivotAngleDeg, 1f, 85f);
			Wheelbase = MathF.Max(wheelbase, 0.05f);

			float bushing = (BushingHardness - SoftDurometer) / (HardBushingDurometer - SoftDurometer);
			float wheel = (WheelHardness - SoftDurometer) / (HardWheelDurometer - SoftDurometer);

			MaxDeckTilt = DegToRad(Lerp(LooseMaxDeckTiltDeg, TightMaxDeckTiltDeg, TruckTightness));
			BushingTurnInRate = Lerp(SoftBushingTurnInRate, HardBushingTurnInRate, bushing);
			BushingReturnRate = Lerp(SoftBushingReturnRate, HardBushingReturnRate, bushing);
			StaticGrip = Lerp(SoftWheelStaticGrip, HardWheelStaticGrip, wheel);
			SlidingGrip = Lerp(SoftWheelSlidingGrip, HardWheelSlidingGrip, wheel);
			PeakSlipAngle = DegToRad(Lerp(SoftWheelPeakSlipDeg, HardWheelPeakSlipDeg, wheel));
			PivotTangentSum = MathF.Tan(DegToRad(FrontPivotAngleDeg)) + MathF.Tan(DegToRad(RearPivotAngleDeg));
			Stiffness = 0.5f * (TruckTightness + bushing);
		}

		/// <summary>0 = loose, 1 = tight.</summary>
		public float TruckTightness { get; }

		/// <summary>Bushing durometer, Shore A.</summary>
		public float BushingHardness { get; }

		/// <summary>Wheel durometer, Shore A.</summary>
		public float WheelHardness { get; }

		/// <summary>Front truck pivot angle, degrees.</summary>
		public float FrontPivotAngleDeg { get; }

		/// <summary>Rear truck pivot angle, degrees.</summary>
		public float RearPivotAngleDeg { get; }

		/// <summary>Front to rear axle distance, metres.</summary>
		public float Wheelbase { get; }

		/// <summary>Largest deck tilt the trucks allow, radians.</summary>
		public float MaxDeckTilt { get; }

		/// <summary>Rate at which the deck tilts toward a larger tilt, 1/s.</summary>
		public float BushingTurnInRate { get; }

		/// <summary>Rate at which the deck returns toward centre, 1/s.</summary>
		public float BushingReturnRate { get; }

		/// <summary>Static friction coefficient between wheels and ground.</summary>
		public float StaticGrip { get; }

		/// <summary>Sliding friction coefficient once the wheels break loose.</summary>
		public float SlidingGrip { get; }

		/// <summary>Wheel slip angle at which the static grip is fully used, radians.</summary>
		public float PeakSlipAngle { get; }

		/// <summary>tan λ_front + tan λ_rear.</summary>
		public float PivotTangentSum { get; }

		/// <summary>Combined truck and bushing stiffness, 0..1; stiffer boards wobble at higher speed.</summary>
		public float Stiffness { get; }

		/// <summary>Steer angle of the front axle at full deck tilt, radians: the maximum turning angle.</summary>
		public float MaxFrontSteerAngle => TruckKinematics.SteerAngle(MaxDeckTilt, DegToRad(FrontPivotAngleDeg));

		/// <summary>Steer angle of the rear axle at full deck tilt, radians.</summary>
		public float MaxRearSteerAngle => TruckKinematics.SteerAngle(MaxDeckTilt, DegToRad(RearPivotAngleDeg));

		/// <summary>Radius of the tightest rolling turn the trucks allow, metres.</summary>
		public float MinTurnRadius => 1f / TruckKinematics.Curvature(MaxDeckTilt, PivotTangentSum, Wheelbase);

		/// <summary>Path curvature for a deck tilt, 1/m; positive for a positive tilt.</summary>
		public float CurvatureForTilt(float deckTilt)
		{
			return TruckKinematics.Curvature(deckTilt, PivotTangentSum, Wheelbase);
		}

		/// <summary>Deck tilt magnitude that produces a curvature magnitude, radians.</summary>
		public float TiltForCurvature(float curvature)
		{
			return TruckKinematics.DeckTiltForCurvature(curvature, PivotTangentSum, Wheelbase);
		}

		private static float Lerp(float from, float to, float t)
		{
			return from + ((to - from) * t);
		}

		private static float DegToRad(float degrees)
		{
			return degrees * (MathF.PI / 180f);
		}
	}
}
