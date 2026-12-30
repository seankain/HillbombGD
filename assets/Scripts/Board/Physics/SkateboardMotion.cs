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

		/// <summary>Forward input held: pushes on the flat at low speed, a tuck downhill or at speed.</summary>
		public bool Forward;
	}

	/// <summary>What the rider does with the forward input.</summary>
	public enum RiderStance
	{
		/// <summary>Standing on the board, without the forward input.</summary>
		Riding,

		/// <summary>Pushing the board along with one foot.</summary>
		Pushing,

		/// <summary>Crouching low for speed, with less room to lean into a turn.</summary>
		Tucked,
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

		/// <summary>
		/// The part of <see cref="TireLateralAccel"/> that comes from the wobble, m/s². Zero in a skid, in
		/// which the wheels push as hard as they can, whatever the steering.
		/// </summary>
		public float WobbleLateralAccel;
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
	/// <para>
	/// The forward input drives the board. On the flat below <see cref="SkateboardTuning.PushMaxSpeed"/>
	/// the rider pushes: each push adds the same speed while the foot is on the ground, and one that has
	/// started is finished. Downhill or from that speed on the rider tucks for as long as the input is
	/// held: an acceleration and less air drag, for a smaller steering range. A powerslide ends both.
	/// </para>
	/// <para>
	/// The rider faces the end of the board that leads: the nose, or the tail when the board rolls
	/// backward (<see cref="Fakie"/>), as after half a turn in the air. A push drives that end forward.
	/// </para>
	/// </remarks>
	public sealed class SkateboardMotion
	{
		private const float RestSpeed = 1e-5f;

		// Part of a push, as a share of its duration, in which the foot is on the ground and drives the
		// board. The rider's Push animation (tools/rider_pose_clips.gd) has the same contact.
		private const float StrokeStart = 0.3f;
		private const float StrokeEnd = 0.65f;

		// m/s. Rolling slower than this the rider does not turn around, and a push drives the nose forward.
		private const float FakieMinSpeed = 1f;

		// Radians. An end of the board leads once it is this much nearer to the direction of travel than
		// sideways; in between, as in a powerslide, the rider does not turn around.
		private const float LeadMargin = 10f * (MathF.PI / 180f);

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

		/// <summary>What the rider does with the forward input.</summary>
		public RiderStance Stance { get; private set; }

		/// <summary>Progress of the current push, 0 to 1; 0 when the rider is not pushing.</summary>
		public float PushProgress { get; private set; }

		/// <summary>True while the rider faces the tail because the board rolls backward.</summary>
		public bool Fakie { get; private set; }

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
			Fakie = false;
			StandUp();
		}

		/// <summary>Sets speed and direction with the board pointing along the direction of travel and the wheels gripping.</summary>
		public void SetRolling(float speed, float yaw)
		{
			Speed = MathF.Max(speed, 0f);
			TravelYaw = WrapAngle(yaw);
			BoardYaw = TravelYaw;
			Skidding = false;
			Powersliding = false;
			Fakie = false;
			StandUp();
		}

		/// <summary>Ends a push or a tuck at once.</summary>
		public void StandUp()
		{
			Stance = RiderStance.Riding;
			PushProgress = 0f;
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
			UpdateStance(input.Forward, ground.AlongTravelGravity, tuning);

			float travelX = MathF.Sin(TravelYaw);
			float travelZ = MathF.Cos(TravelYaw);
			float velocityX = Speed * travelX;
			float velocityZ = Speed * travelZ;
			float rollingSpeed = (velocityX * MathF.Sin(BoardYaw)) + (velocityZ * MathF.Cos(BoardYaw));

			// Rolling backward reverses the steering; mirror the tilt so right input still turns right.
			float rollSign = rollingSpeed < -0.1f * Speed ? -1f : 1f;

			// ── Deck tilt target ──────────────────────────────────────────────
			// Full input asks for the rider's full lean, g·tan(lean), or for the trucks' full tilt
			// when that cannot reach it: tightness limits slow turns, the rider limits fast ones. A
			// tucked rider reaches only a share of either.
			float steerSpeed = MathF.Max(Speed, tuning.MinSteerSpeed);
			float leanAccel = gravity * MathF.Tan(tuning.RiderMaxLean);
			float leanLimitedTilt = setup.TiltForCurvature(leanAccel / (steerSpeed * steerSpeed));
			float tiltRange = SteerShare(tuning) * MathF.Min(setup.MaxDeckTilt, leanLimitedTilt);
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
			float wobbleAccel = 0f;
			if (wobble > 0f)
			{
				WobblePhase = (WobblePhase + (MathF.Tau * tuning.WobbleFrequency * dt)) % MathF.Tau;
				wobbleAccel = wobble * tuning.WobbleMaxLateralAccel * MathF.Sin(WobblePhase);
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

			// ── Gravity, push or tuck, air drag, rolling resistance ───────────
			float leftX = travelZ;
			float leftZ = -travelX;
			float alongTravel = ground.AlongTravelGravity + Drive(rollingSpeed, tuning, dt);
			float dragPerMass = DragPerMass(tuning);
			float accelX = (alongTravel * travelX) + (ground.LateralGravity * leftX);
			float accelZ = (alongTravel * travelZ) + (ground.LateralGravity * leftZ);
			accelX -= dragPerMass * Speed * velocityX;
			accelZ -= dragPerMass * Speed * velocityZ;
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
			report.WobbleLateralAccel = Skidding ? 0f : wobbleAccel;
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
			UpdateFacing();
			return report;
		}

		/// <summary>
		/// Advances the board in the air by <paramref name="dt"/> seconds: air drag on the speed, the
		/// unloaded bushings recentre the deck, steer input turns the direction of travel and, with the
		/// slide input held, spins the board instead. A push ends in the air; a tuck lasts until the
		/// forward input is released or the board spins, and none starts before the landing.
		/// </summary>
		public void StepAirborne(in SkateboardSetup setup, in SkateboardTuning tuning, in BoardInput input, float dt)
		{
			if (dt <= 0f)
			{
				return;
			}

			float steer = Math.Clamp(input.Steer, -1f, 1f);
			bool spinning = input.Slide && MathF.Abs(steer) > 0.1f;
			if (Stance == RiderStance.Pushing || !input.Forward || spinning)
			{
				StandUp();
			}

			Skidding = false;
			Powersliding = false;
			DeckTilt *= MathF.Exp(-setup.BushingReturnRate * dt);
			Speed = MathF.Max(Speed - (DragPerMass(tuning) * Speed * Speed * dt), 0f);

			if (spinning)
			{
				BoardYaw = WrapAngle(BoardYaw - (steer * tuning.AirSpinRate * dt));
			}
			else
			{
				float turn = -steer * SteerShare(tuning) * tuning.AirSteerRate * dt;
				TravelYaw = WrapAngle(TravelYaw + turn);
				BoardYaw = WrapAngle(BoardYaw + turn);
			}

			UpdateFacing();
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

		/// <summary>Chooses between riding, pushing and tucking; a push that has started is finished first.</summary>
		private void UpdateStance(bool forward, float alongTravelGravity, in SkateboardTuning tuning)
		{
			RiderStance last = Stance;
			if (last == RiderStance.Pushing && PushProgress < 1f && !Powersliding)
			{
				return;
			}

			float overrun = last == RiderStance.Pushing ? PushProgress - 1f : 0f;
			StandUp();
			if (!forward || Powersliding)
			{
				return;
			}

			// The rider starts either one facing the way it drives the board.
			bool rollsBackward = MathF.Abs(SlipAngle) > MathF.PI * 0.5f;
			bool downhill = alongTravelGravity >= tuning.Gravity * MathF.Sin(tuning.TuckMinSlope);
			if (downhill || Speed >= tuning.PushMaxSpeed)
			{
				Stance = RiderStance.Tucked;
				if (last != RiderStance.Tucked)
				{
					Fakie = rollsBackward;
				}
			}
			else
			{
				// Consecutive pushes keep their rhythm at any step length.
				Stance = RiderStance.Pushing;
				PushProgress = overrun;
				Fakie = rollsBackward && Speed >= FakieMinSpeed;
			}
		}

		/// <summary>Turns the rider to the end of the board that leads. A push is finished facing the way it started.</summary>
		private void UpdateFacing()
		{
			if (Speed < FakieMinSpeed || Stance == RiderStance.Pushing)
			{
				return;
			}

			float pastSideways = MathF.Abs(SlipAngle) - (MathF.PI * 0.5f);
			if (MathF.Abs(pastSideways) > LeadMargin)
			{
				Fakie = pastSideways > 0f;
			}
		}

		/// <summary>Acceleration along the direction of travel from a push or the tuck, m/s²; advances the push.</summary>
		private float Drive(float rollingSpeed, in SkateboardTuning tuning, float dt)
		{
			if (Stance != RiderStance.Pushing)
			{
				return Stance == RiderStance.Tucked ? tuning.TuckAcceleration : 0f;
			}

			float strokeBefore = StrokeShare(PushProgress);
			PushProgress += dt / MathF.Max(tuning.PushDuration, dt);
			float acceleration = tuning.PushSpeedGain * (StrokeShare(PushProgress) - strokeBefore) / dt;
			bool facesTravel = Fakie == (rollingSpeed < 0f);
			return facesTravel ? acceleration : -acceleration;
		}

		/// <summary>Share of a push's speed gain reached at a progress; it rises smoothly while the foot is on the ground.</summary>
		private static float StrokeShare(float progress)
		{
			float stroke = Math.Clamp((progress - StrokeStart) / (StrokeEnd - StrokeStart), 0f, 1f);
			return stroke * stroke * (3f - (2f * stroke));
		}

		private float SteerShare(in SkateboardTuning tuning)
		{
			return Stance == RiderStance.Tucked ? tuning.TuckSteerFactor : 1f;
		}

		private float DragPerMass(in SkateboardTuning tuning)
		{
			return Stance == RiderStance.Tucked ? tuning.TuckDragFactor * tuning.DragPerMass : tuning.DragPerMass;
		}

		private static float DegToRad(float degrees)
		{
			return degrees * (MathF.PI / 180f);
		}
	}
}
