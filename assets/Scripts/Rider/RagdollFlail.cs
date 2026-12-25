using System;
using System.Collections.Generic;
using System.Numerics;

namespace HillBomb3d.Rider
{
	/// <summary>A swing about one joint axis, in degrees from the rest pose.</summary>
	public readonly struct FlailSwing
	{
		/// <param name="centre">Angle the swing goes about, degrees.</param>
		/// <param name="amplitude">How far it goes to either side, degrees.</param>
		/// <param name="phase">Where in the swing the fall starts, in whole swings.</param>
		public FlailSwing(float centre, float amplitude, float phase)
		{
			Centre = centre;
			Amplitude = amplitude;
			Phase = phase;
		}

		public float Centre { get; }

		public float Amplitude { get; }

		public float Phase { get; }

		/// <summary>The angle after a number of <paramref name="swings"/>, degrees.</summary>
		public float At(float swings)
		{
			return Centre + (Amplitude * MathF.Sin(MathF.Tau * (swings + Phase)));
		}

		/// <summary>The swing of the same joint on the other side of the body: half a swing later, and reversed when <paramref name="reverse"/> is set.</summary>
		public FlailSwing Opposite(bool reverse)
		{
			return new FlailSwing(reverse ? -Centre : Centre, reverse ? -Amplitude : Amplitude, Phase + 0.5f);
		}
	}

	/// <summary>What one joint of the ragdoll does while the rider flails.</summary>
	public sealed class FlailJoint
	{
		public FlailJoint(string bone, float torquePerKg, FlailSwing twist, FlailSwing swingY, FlailSwing swingZ)
		{
			Bone = bone;
			TorquePerKg = torquePerKg;
			Twist = twist;
			SwingY = swingY;
			SwingZ = swingZ;
		}

		/// <summary>Bone of the segment the joint carries, as in <see cref="RagdollSegmentSpec.Bone"/>.</summary>
		public string Bone { get; }

		/// <summary>Largest torque about each axis, N·m per kg of the rider's whole mass.</summary>
		public float TorquePerKg { get; }

		public FlailSwing Twist { get; }

		public FlailSwing SwingY { get; }

		public FlailSwing SwingZ { get; }

		/// <summary>Angles the joint is driven toward after a number of <paramref name="swings"/>, radians.</summary>
		public JointAngles Target(float swings)
		{
			return new JointAngles(
				RagdollMath.DegToRad(Twist.At(swings)),
				RagdollMath.DegToRad(SwingY.At(swings)),
				RagdollMath.DegToRad(SwingZ.At(swings)));
		}
	}

	/// <summary>
	/// The movements of a rider who falls at speed: every joint opens out of the pose of the crash, such
	/// as the tuck, and swings about an open one, the arms in circles and the legs kicking in turn.
	/// Engine-free; <c>RiderRagdoll</c> drives its joints with it.
	/// </summary>
	public static class RagdollFlail
	{
		// 1/s: a joint closes this share of its distance to the target per second, up to the largest rate.
		private const float Gain = 12f;
		private const float MaxRate = 12f; // rad/s

		private static readonly FlailSwing _still = new FlailSwing(0f, 0f, 0f);

		/// <summary>
		/// One entry per segment of <see cref="RiderRagdollRig.Segments"/>, in the same order, with the
		/// angles and signs of its ranges; the root has no joint.
		/// </summary>
		public static IReadOnlyList<FlailJoint> Joints { get; } = CreateJoints();

		/// <summary>
		/// Angular velocity, rad/s about the joint axes of the child, that turns a joint from
		/// <paramref name="relative"/>, the child's rotation relative to its parent in the joint frame,
		/// toward <paramref name="target"/> by the shortest way.
		/// </summary>
		public static Vector3 Rate(Quaternion relative, JointAngles target)
		{
			Quaternion turn = Quaternion.Conjugate(relative) * RagdollMath.Compose(target);
			if (turn.W < 0f)
			{
				turn = Quaternion.Negate(turn);
			}

			var axis = new Vector3(turn.X, turn.Y, turn.Z);
			float sine = axis.Length();
			if (sine < 1e-6f)
			{
				return Vector3.Zero;
			}

			float angle = 2f * MathF.Atan2(sine, turn.W);
			return axis * (MathF.Min(Gain * angle, MaxRate) / sine);
		}

		/// <summary>The same for a hinge, from its <paramref name="bend"/> to the target's, radians: rad/s about its Z axis.</summary>
		public static float HingeRate(float bend, JointAngles target)
		{
			return Math.Clamp(Gain * (target.SwingZ - bend), -MaxRate, MaxRate);
		}

		private static FlailJoint[] CreateJoints()
		{
			// Left arm: out to the side, circling through 50° up and down and 40° back and forth. Left leg:
			// the thigh kicks through 60°, a little out to the side, and the knee follows it.
			var arm = new FlailJoint("LeftArm", 0.5f,
				_still, new FlailSwing(-5f, 50f, 0f), new FlailSwing(-15f, 40f, 0.25f));
			var foreArm = new FlailJoint("LeftForeArm", 0.2f,
				_still, _still, new FlailSwing(-35f, 25f, 0.1f));
			var thigh = new FlailJoint("LeftUpLeg", 1.2f,
				_still, new FlailSwing(12f, 6f, 0f), new FlailSwing(25f, 30f, 0f));
			var shin = new FlailJoint("LeftLeg", 0.6f,
				_still, _still, new FlailSwing(-40f, 28f, 0.8f));
			var foot = new FlailJoint("LeftFoot", 0.1f,
				_still, _still, new FlailSwing(-10f, 12f, 0f));

			return new[]
			{
				new FlailJoint("Hips", 0f, _still, _still, _still),
				new FlailJoint("Spine02", 1f, new FlailSwing(0f, 8f, 0f), _still, new FlailSwing(0f, 8f, 0.3f)),
				new FlailJoint("Spine", 1f, new FlailSwing(0f, 10f, 0.1f), _still, new FlailSwing(0f, 6f, 0.4f)),
				new FlailJoint("Head", 0.2f, new FlailSwing(0f, 15f, 0.2f), _still, new FlailSwing(0f, 10f, 0.5f)),
				arm,
				foreArm,
				Opposite(arm, "RightArm", isArm: true),
				Opposite(foreArm, "RightForeArm", isArm: true),
				thigh,
				shin,
				foot,
				Opposite(thigh, "RightUpLeg", isArm: false),
				Opposite(shin, "RightLeg", isArm: false),
				Opposite(foot, "RightFoot", isArm: false),
			};
		}

		/// <summary>
		/// The joint on the right that does what one on the left does, half a swing later. Mirrored, every
		/// twist turns the other way, and so does an arm's swing about Z and a leg's about Y.
		/// </summary>
		private static FlailJoint Opposite(FlailJoint left, string bone, bool isArm)
		{
			return new FlailJoint(bone, left.TorquePerKg,
				left.Twist.Opposite(true), left.SwingY.Opposite(!isArm), left.SwingZ.Opposite(isArm));
		}
	}

	/// <summary>
	/// How hard the rider flails through a fall: it sets in once the impact has thrown the body, as
	/// strong as the crash was fast, lasts as long as the body moves fast and then fades out.
	/// Engine-free.
	/// </summary>
	public sealed class FlailFade
	{
		private float _crash;
		private float _elapsed;
		private float _fade;

		/// <summary>Seconds the flail takes to set in. At full strength from the start, the legs would press the feet out of their joints in the impact.</summary>
		public float OnsetSeconds { get; set; } = 0.15f;

		/// <summary>Seconds after the crash before it can fade.</summary>
		public float HoldSeconds { get; set; } = 0.6f;

		/// <summary>Seconds after the crash at which it fades even if the body still moves fast.</summary>
		public float MaxSeconds { get; set; } = 2.5f;

		/// <summary>Seconds the fade takes. A quick one drops the body on its limbs and leaves them wedged under it, bent out of their joints.</summary>
		public float FadeSeconds { get; set; } = 1.5f;

		/// <summary>Speed, m/s, under which the body has slowed down enough for the flail to fade.</summary>
		public float CalmSpeed { get; set; } = 3f;

		/// <summary>Crash speed, m/s, up to which the rider does not flail.</summary>
		public float MinCrashSpeed { get; set; } = 3f;

		/// <summary>Crash speed, m/s, from which the rider flails with full strength.</summary>
		public float FullCrashSpeed { get; set; } = 9f;

		/// <summary>Strength of the flail now, 0 to 1.</summary>
		public float Strength => _crash * Math.Min(_elapsed / Math.Max(OnsetSeconds, 1e-3f), 1f) * (1f - _fade);

		/// <summary>True when the flail has faded, or the crash was too slow for one.</summary>
		public bool Over => _crash <= 0f || _fade >= 1f;

		/// <summary>Starts a fall after a crash at <paramref name="crashSpeed"/>, m/s.</summary>
		public void Start(float crashSpeed)
		{
			_crash = Math.Clamp((crashSpeed - MinCrashSpeed) / Math.Max(FullCrashSpeed - MinCrashSpeed, 1e-3f), 0f, 1f);
			_elapsed = 0f;
			_fade = 0f;
		}

		/// <summary>Advances the fall by <paramref name="seconds"/> with the body moving at <paramref name="speed"/>, m/s.</summary>
		public void Update(float speed, float seconds)
		{
			_elapsed += seconds;
			bool fades = _fade > 0f || _elapsed > MaxSeconds || (_elapsed > HoldSeconds && speed < CalmSpeed);
			if (fades)
			{
				_fade = Math.Min(_fade + (seconds / Math.Max(FadeSeconds, 1e-3f)), 1f);
			}
		}
	}
}
