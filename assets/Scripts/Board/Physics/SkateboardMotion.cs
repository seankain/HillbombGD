using System;

namespace HillBomb3d.Board.Physics
{
	/// <summary>Rider input for one step of <see cref="SkateboardMotion"/>.</summary>
	public struct BoardInput
	{
		/// <summary>Steer input, -1 (full left) to 1 (full right).</summary>
		public float Steer;

		/// <summary>Slide input held: a powerslide on the ground, a spin in the air (with a steer direction).</summary>
		public bool Slide;
	}

	/// <summary>The ground under the board, resolved along the current direction of travel.</summary>
	public struct GroundSample
	{
		/// <summary>Gravity along the direction of travel in the ground plane, m/s², positive forward (downhill).</summary>
		public float AlongTravelGravity;

		/// <summary>Gravity across the direction of travel in the ground plane, m/s², positive to the left.</summary>
		public float LateralGravity;

		/// <summary>Cosine of the ground slope: the normal force per unit weight.</summary>
		public float NormalLoadFactor;

		/// <summary>Flat ground.</summary>
		public static GroundSample Flat => new GroundSample { NormalLoadFactor = 1f };

		/// <summary>
		/// A plane sloping down at <paramref name="slope"/> radians, travelling <paramref name="heading"/>
		/// radians to the right of the fall line (downhill then lies to the left).
		/// </summary>
		public static GroundSample Slope(float slope, float heading, float gravity)
		{
			return new GroundSample
			{
				AlongTravelGravity = gravity * MathF.Sin(slope) * MathF.Cos(heading),
				LateralGravity = gravity * MathF.Sin(slope) * MathF.Sin(heading),
				NormalLoadFactor = MathF.Cos(slope),
			};
		}
	}

	/// <summary>What one grounded step of <see cref="SkateboardMotion"/> did, for HUDs, cameras and tests.</summary>
	public struct BoardStepReport
	{
		/// <summary>Deck tilt the rider asked for, radians, positive right.</summary>
		public float TargetDeckTilt;

		/// <summary>Deck tilt that steered this step, including wobble, radians.</summary>
		public float SteeringDeckTilt;

		/// <summary>Front axle steer angle, radians, positive right.</summary>
		public float FrontSteerAngle;

		/// <summary>Rear axle steer angle, radians, positive right (the rear axle turns the other way).</summary>
		public float RearSteerAngle;

		/// <summary>Path curvature the trucks steer, 1/m, positive right.</summary>
		public float Curvature;

		/// <summary>Side acceleration the wheels applied, m/s², positive to the board's right.</summary>
		public float TireLateralAccel;

		/// <summary>Static grip limit of the side acceleration, m/s².</summary>
		public float GripLimit;

		/// <summary>Speed lost to tyre slip while cornering, m/s².</summary>
		public float CorneringDrag;

		/// <summary>Wobble strength, 0..1.</summary>
		public float WobbleIntensity;

		/// <summary>Speed at which wobble starts for this setup, m/s.</summary>
		public float WobbleOnsetSpeed;
	}

	/// <summary>
	/// Planar motion of a skateboard: speed, direction of travel, board heading, deck tilt and wheel
	/// grip. Engine-free; <c>BoardController</c> feeds it input and ground data each physics step.
	/// </summary>
	/// <remarks>
	/// Angles are yaw in the ground plane: forward is (sin yaw, cos yaw) in (x, z), and yaw grows
	/// toward +x, which is the rider's left. Steer input, deck tilt and lean are positive to the right,
	/// so a right turn lowers the yaw.
	/// <para>
	/// Each grounded step: the steer input sets a target deck tilt, the bushings move the deck toward
	/// it, the trucks turn the tilt into a curvature (<see cref="TruckKinematics"/>) and the board
	/// yaws at rolling speed × curvature. Gravity, air drag and rolling resistance change the
	/// velocity, then the wheels push sideways to keep it along the board. Up to the static grip the
	/// wheels hold and the velocity turns with the board; beyond it they skid with the sliding grip,
	/// the velocity lags the board, and the side force also brakes. A powerslide is a skid the rider
	/// starts on purpose by swinging the board across the direction of travel.
	/// </para>
	/// </remarks>
	public sealed class SkateboardMotion
	{
		private const float RestSpeed = 1e-5f;

		/// <summary>Speed along <see cref="TravelYaw"/>, m/s, never negative.</summary>
		public float Speed { get; set; }

		/// <summary>Direction of travel, radians.</summary>
		public float TravelYaw { get; set; }

		/// <summary>Direction the nose points, radians.</summary>
		public float BoardYaw { get; set; }

		/// <summary>Deck tilt relative to the trucks, radians, positive right.</summary>
		public float DeckTilt { get; set; }

		/// <summary>True while the wheels slide sideways.</summary>
		public bool Skidding { get; set; }

		/// <summary>True while the rider holds a powerslide.</summary>
		public bool Powersliding { get; set; }

		/// <summary>+1 for a powerslide to the right, -1 to the left.</summary>
		public float SlideDirection { get; set; }

		/// <summary>Phase of the wobble oscillator, radians.</summary>
		public float WobblePhase { get; set; }

		/// <summary>Board heading minus direction of travel, radians in (-π, π]; π when rolling backward.</summary>
		public float SlipAngle => WrapAngle(BoardYaw - TravelYaw);

		/// <summary>Stops the board, pointing and travelling along <paramref name="yaw"/>.</summary>
		public void Reset(float yaw)
		{
			Speed = 0f;
			TravelYaw = WrapAngle(yaw);
			BoardYaw = TravelYaw;
			DeckTilt = 0f;
			Skidding = false;
			Powersliding = false;
			SlideDirection = 0f;
			WobblePhase = 0f;
		}

		/// <summary>Sets speed and direction with the board pointing along the direction of travel and the wheels gripping.</summary>
		public void SetRolling(float speed, float yaw)
		{
			Speed = MathF.Max(speed, 0f);
			TravelYaw = WrapAngle(yaw);
			BoardYaw = TravelYaw;
			Skidding = false;
			Powersliding = false;
		}

		/// <summary>
		/// Changes the velocity at once, as a bump does, by <paramref name="along"/> in the direction of
		/// travel and <paramref name="left"/> to its left, m/s. The board keeps pointing where it did, so
		/// after a bump from the side the wheels skid until they grip again.
		/// </summary>
		public void Bump(float along, float left)
		{
			float forward = Speed + along;
			Speed = MathF.Sqrt((forward * forward) + (left * left));
			if (Speed > RestSpeed)
			{
				TravelYaw = WrapAngle(TravelYaw + MathF.Atan2(left, forward));
			}
		}

		/// <summary>Advances the board on the ground by <paramref name="dt"/> seconds.</summary>
		public BoardStepReport StepGrounded(
			in SkateboardSetup setup,
			in SkateboardTuning tuning,
			in BoardInput input,
			in GroundSample ground,
			float dt)
		{
			var report = new BoardStepReport();
			if (dt <= 0f)
			{
				return report;
			}

			float gravity = tuning.Gravity;
			float steer = Math.Clamp(input.Steer, -1f, 1f);
			UpdatePowerslide(input.Slide, steer);

			float travelX = MathF.Sin(TravelYaw);
			float travelZ = MathF.Cos(TravelYaw);
			float velocityX = Speed * travelX;
			float velocityZ = Speed * travelZ;
			float rollingSpeed = (velocityX * MathF.Sin(BoardYaw)) + (velocityZ * MathF.Cos(BoardYaw));

			// Rolling backward reverses the steering; mirror the tilt so right input still turns right.
			float rollSign = rollingSpeed < -0.1f * Speed ? -1f : 1f;

			// ── Deck tilt target ──────────────────────────────────────────────
			// Full input asks for the rider's full lean, g·tan(lean), or for the trucks' full tilt
			// when that cannot reach it: tightness limits slow turns, the rider limits fast ones.
			float steerSpeed = MathF.Max(Speed, tuning.MinSteerSpeed);
			float leanAccel = gravity * MathF.Tan(tuning.RiderMaxLean);
			float leanLimitedTilt = setup.TiltForCurvature(leanAccel / (steerSpeed * steerSpeed));
			float tiltRange = MathF.Min(setup.MaxDeckTilt, leanLimitedTilt);
			float targetTilt = Powersliding ? 0f : steer * tiltRange * rollSign;
			report.TargetDeckTilt = targetTilt;

			// ── Bushings ──────────────────────────────────────────────────────
			bool compressing = (targetTilt * DeckTilt >= 0f) && (MathF.Abs(targetTilt) > MathF.Abs(DeckTilt));
			float bushingRate = compressing ? setup.BushingTurnInRate : setup.BushingReturnRate;
			DeckTilt = targetTilt + ((DeckTilt - targetTilt) * MathF.Exp(-bushingRate * dt));
			DeckTilt = Math.Clamp(DeckTilt, -setup.MaxDeckTilt, setup.MaxDeckTilt);

			// ── Speed wobble ──────────────────────────────────────────────────
			// An oscillating side acceleration above an onset speed that stiffer trucks raise.
			float wobbleOnset = tuning.WobbleOnsetSpeed * (0.7f + (0.6f * setup.Stiffness));
			float wobble = WobbleIntensity(Speed, wobbleOnset, tuning.WobbleRampSpeed);
			float wobbleTilt = 0f;
			if (wobble > 0f)
			{
				WobblePhase = (WobblePhase + (MathF.Tau * tuning.WobbleFrequency * dt)) % MathF.Tau;
				float wobbleAccel = wobble * tuning.WobbleMaxLateralAccel * MathF.Sin(WobblePhase);
				wobbleTilt = MathF.Sign(wobbleAccel) * setup.TiltForCurvature(wobbleAccel / (steerSpeed * steerSpeed));
			}

			report.WobbleIntensity = wobble;
			report.WobbleOnsetSpeed = wobbleOnset;

			float steeringTilt = Math.Clamp(DeckTilt + wobbleTilt, -setup.MaxDeckTilt, setup.MaxDeckTilt);
			float curvature = setup.CurvatureForTilt(steeringTilt);
			report.SteeringDeckTilt = steeringTilt;
			report.Curvature = curvature;
			report.FrontSteerAngle = TruckKinematics.SteerAngle(steeringTilt, DegToRad(setup.FrontPivotAngleDeg));
			report.RearSteerAngle = TruckKinematics.SteerAngle(steeringTilt, DegToRad(setup.RearPivotAngleDeg));

			// ── Heading ───────────────────────────────────────────────────────
			if (Powersliding)
			{
				float slideHeading = TravelYaw - (SlideDirection * tuning.SlideAngle);
				BoardYaw += WrapAngle(slideHeading - BoardYaw) * (1f - MathF.Exp(-tuning.SlideRotateRate * dt));
			}
			else
			{
				float kinematicSpeed = MathF.Abs(rollingSpeed) < tuning.MinSteerSpeed
					? tuning.MinSteerSpeed * rollSign
					: rollingSpeed;
				BoardYaw -= kinematicSpeed * curvature * dt;

				if (Skidding)
				{
					// The rider straightens a sliding board toward the nearer rolling direction.
					float slip = WrapAngle(BoardYaw - TravelYaw);
					float misalignment = MathF.Abs(slip) > MathF.PI * 0.5f ? slip - MathF.CopySign(MathF.PI, slip) : slip;
					BoardYaw -= misalignment * (1f - MathF.Exp(-tuning.SlideRecoveryRate * dt));
				}
			}

			BoardYaw = WrapAngle(BoardYaw);
			float headingX = MathF.Sin(BoardYaw);
			float headingZ = MathF.Cos(BoardYaw);

			// ── Gravity, air drag, rolling resistance ─────────────────────────
			float leftX = travelZ;
			float leftZ = -travelX;
			float accelX = (ground.AlongTravelGravity * travelX) + (ground.LateralGravity * leftX);
			float accelZ = (ground.AlongTravelGravity * travelZ) + (ground.LateralGravity * leftZ);
			accelX -= tuning.DragPerMass * Speed * velocityX;
			accelZ -= tuning.DragPerMass * Speed * velocityZ;
			float nextX = velocityX + (accelX * dt);
			float nextZ = velocityZ + (accelZ * dt);

			float load = gravity * MathF.Max(ground.NormalLoadFactor, 0f);
			float rolling = (nextX * headingX) + (nextZ * headingZ);
			float rollingLoss = MathF.Min(tuning.RollingResistance * load * dt, MathF.Abs(rolling));
			nextX -= MathF.Sign(rolling) * rollingLoss * headingX;
			nextZ -= MathF.Sign(rolling) * rollingLoss * headingZ;

			// ── Wheel side force ──────────────────────────────────────────────
			// The wheels roll freely along the board and resist motion along the axles.
			float boardLeftX = headingZ;
			float boardLeftZ = -headingX;
			float sideVelocity = (nextX * boardLeftX) + (nextZ * boardLeftZ);
			float staticLimit = setup.StaticGrip * load;
			float slidingLimit = setup.SlidingGrip * load;
			float neededAccel = MathF.Abs(sideVelocity) / dt;
			float sideAccel;
			if (neededAccel <= (Skidding ? slidingLimit : staticLimit))
			{
				sideAccel = -sideVelocity / dt;
				Skidding = false;
			}
			else
			{
				sideAccel = -MathF.Sign(sideVelocity) * slidingLimit;
				Skidding = true;
			}

			nextX += sideAccel * dt * boardLeftX;
			nextZ += sideAccel * dt * boardLeftZ;
			report.TireLateralAccel = -sideAccel;
			report.GripLimit = staticLimit;

			// ── Cornering drag ────────────────────────────────────────────────
			// Gripping wheels carry a side load at a slip angle that grows to the peak angle at the
			// grip limit; the side force tilted by that angle drags against the motion.
			if (!Skidding && staticLimit > 0f)
			{
				float side = MathF.Abs(sideAccel);
				float tyreSlip = MathF.Min(side / staticLimit, 1f) * setup.PeakSlipAngle;
				float drag = side * MathF.Sin(tyreSlip);
				float speed = MathF.Sqrt((nextX * nextX) + (nextZ * nextZ));
				if (speed > 1e-6f)
				{
					float scale = MathF.Max(speed - (drag * dt), 0f) / speed;
					nextX *= scale;
					nextZ *= scale;
				}

				report.CorneringDrag = drag;
			}

			Speed = MathF.Sqrt((nextX * nextX) + (nextZ * nextZ));
			// At rest the direction of travel is undefined; take the board's so it starts rolling forward.
			TravelYaw = Speed > RestSpeed ? MathF.Atan2(nextX, nextZ) : BoardYaw;
			return report;
		}

		/// <summary>
		/// Advances the board in the air by <paramref name="dt"/> seconds: air drag on the speed, the
		/// unloaded bushings recentre the deck, steer input turns the direction of travel and, with the
		/// slide input held, spins the board instead.
		/// </summary>
		public void StepAirborne(in SkateboardSetup setup, in SkateboardTuning tuning, in BoardInput input, float dt)
		{
			if (dt <= 0f)
			{
				return;
			}

			Skidding = false;
			Powersliding = false;
			DeckTilt *= MathF.Exp(-setup.BushingReturnRate * dt);
			Speed = MathF.Max(Speed - (tuning.DragPerMass * Speed * Speed * dt), 0f);

			float steer = Math.Clamp(input.Steer, -1f, 1f);
			if (input.Slide && MathF.Abs(steer) > 0.1f)
			{
				BoardYaw = WrapAngle(BoardYaw - (steer * tuning.AirSpinRate * dt));
			}
			else
			{
				float turn = -steer * tuning.AirSteerRate * dt;
				TravelYaw = WrapAngle(TravelYaw + turn);
				BoardYaw = WrapAngle(BoardYaw + turn);
			}
		}

		/// <summary>Wobble strength, 0..1, at a speed for an onset speed and ramp.</summary>
		public static float WobbleIntensity(float speed, float onsetSpeed, float rampSpeed)
		{
			if (rampSpeed <= 0f)
			{
				return speed > onsetSpeed ? 1f : 0f;
			}

			return Math.Clamp((speed - onsetSpeed) / rampSpeed, 0f, 1f);
		}

		/// <summary>Wraps an angle to (-π, π].</summary>
		public static float WrapAngle(float angle)
		{
			float wrapped = MathF.IEEERemainder(angle, MathF.Tau);
			return wrapped <= -MathF.PI ? wrapped + MathF.Tau : wrapped;
		}

		private void UpdatePowerslide(bool slideHeld, float steer)
		{
			bool wantsSlide = slideHeld && MathF.Abs(steer) > 0.1f;
			if (wantsSlide && !Powersliding)
			{
				Powersliding = true;
				SlideDirection = MathF.Sign(steer);
			}
			else if (!wantsSlide)
			{
				Powersliding = false;
			}
		}

		private static float DegToRad(float degrees)
		{
			return degrees * (MathF.PI / 180f);
		}
	}
}
