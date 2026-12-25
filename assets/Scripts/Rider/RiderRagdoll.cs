using System;
using System.Collections.Generic;
using System.Linq;
using Godot;
using HillBomb3d.Replay;

namespace HillBomb3d.Rider
{
	/// <summary>
	/// The rider's ragdoll. <see cref="Activate"/> replaces the animated rider with rigid bodies, one
	/// per segment of <see cref="RiderRagdollRig.Segments"/>, in the pose the rider was shown in and
	/// with its momentum, joined by six-DOF and hinge joints with anatomical limits. Each physics step the
	/// skeleton is posed from the bodies, so the skinned mesh falls with them, and the rider node
	/// follows the pelvis. <see cref="Deactivate"/> removes the bodies and gives the rider back to its
	/// animation and IK.
	/// </summary>
	/// <remarks>
	/// The bodies are plain <see cref="RigidBody3D"/> nodes, created on activation. Their collision
	/// hulls are fitted once to the skinned mesh in its rest pose: each segment takes the vertices
	/// skinned mostly to its bone or to a bone it carries. Joint frames come from the rest pose, so
	/// the limits stay anatomical whatever pose the rider crashes in. Elbows and knees are hinge
	/// joints, which hold their two other rotations far more firmly under load than a six-DOF joint
	/// with a narrow range; each turns its frame about the limb so that the crash pose's bend lies in
	/// the hinge's plane. Where the crash pose still lies past a limit, that limit is widened to
	/// include it so the joint does not snap.
	/// <para>
	/// In a fall at speed the joints' motors open the body out of the crash pose and swing the arms and
	/// legs (<see cref="RagdollFlail"/>) until the body slows down. They turn the segments against each
	/// other only, so they do not change the course of the body through the air.
	/// </para>
	/// </remarks>
	[GlobalClass]
	public partial class RiderRagdoll : Node
	{
		/// <summary>The node that holds the rider model; it leaves its parent and follows the pelvis while the ragdoll is active.</summary>
		[Export] public Node3D Rider;

		[ExportGroup("Bodies")]
		[Export] public float TotalMass = 70f; // kg
		[Export] public float LinearDamp = 0.05f;
		[Export] public float AngularDamp = 0.8f;
		/// <summary>Surface of the bodies; null uses friction 0.8 and bounce 0.05.</summary>
		[Export] public PhysicsMaterial Material;
		[Export(PropertyHint.Layers3DPhysics)] public uint CollisionLayer = 1u << 4;
		/// <summary>The world on layer 1 and the movable obstacles on layer 2.</summary>
		[Export(PropertyHint.Layers3DPhysics)] public uint CollisionMask = 1u | (1u << 1);
		/// <summary>Directions sampled to pick hull corners; each hull has at most this many points.</summary>
		[Export(PropertyHint.Range, "16,256,1")] public int HullDirections = 96;
		/// <summary>
		/// Least radius of gyration of a body about each of its axes, m; 0 leaves the inertia to the hull.
		/// The small segments' own, 0.04 to 0.1 m, lets them turn so easily that the solver does not
		/// hold their joints within the limits under the load of the heavy ones.
		/// </summary>
		[Export] public float MinGyrationRadius = 0.1f;

		[ExportGroup("Joints")]
		/// <summary>Torque each joint resists turning with, per kg of the segment it carries, N·m/kg.</summary>
		[Export] public float JointFrictionPerKg = 0.6f;
		/// <summary>Room, degrees, kept beyond the crash pose when it lies past a joint limit.</summary>
		[Export] public float LimitMarginDeg = 3f;
		/// <summary>Smallest bend of an elbow or knee, degrees, from which the hinge takes its plane from the crash pose.</summary>
		[Export] public float HingeFromPoseMinDeg = 10f;

		[ExportGroup("Launch")]
		/// <summary>
		/// Share of the momentum the impact took from the board that the feet keep; the share rises to
		/// all of it at the head, so the upper body carries on over the obstacle.
		/// </summary>
		[Export(PropertyHint.Range, "0,1,0.05")] public float FeetMomentumFraction = 0.6f;

		[ExportGroup("Flail")]
		/// <summary>Strength of the rider's movements in a fast fall, share of the torques in <see cref="RagdollFlail"/>; 0 lets the body fall limp.</summary>
		[Export(PropertyHint.Range, "0,2,0.05")] public float FlailStrength = 1f;
		/// <summary>Swings of the arms and legs per second.</summary>
		[Export(PropertyHint.Range, "0,4,0.1,suffix:Hz")] public float FlailRate = 1.5f;

		private readonly List<RigidBody3D> _bodies = new List<RigidBody3D>();
		private readonly List<Rid> _joints = new List<Rid>();
		private readonly List<AnimationMixer> _stoppedMixers = new List<AnimationMixer>();
		private readonly List<SkeletonModifier3D> _stoppedModifiers = new List<SkeletonModifier3D>();
		private readonly FlailFade _flail = new FlailFade();
		private float _flailSwings; // swings since the crash
		private Skeleton3D _skeleton;
		private Transform3D _riderRest;
		private Rig _rig;
		private bool _rigFailed;
		private PhysicsBody3D _board;
		private float[] _poseBeforeCrash = Array.Empty<float>();
		private Transform3D _skeletonInRider;
		private Transform3D _pelvisPose;            // root bone pose at activation, skeleton space
		private Transform3D[] _carry = Array.Empty<Transform3D>(); // parent segment bone frame -> bone's parent frame
		private Transform3D[] _globals = Array.Empty<Transform3D>(); // per segment, skeleton space, this step
		private Vector3[] _anchorInParent = Array.Empty<Vector3>(); // joint position in the parent body's frame
		private Basis[] _jointInParent = Array.Empty<Basis>(); // joint axes in the parent body's frame, this activation
		private Basis[] _jointInChild = Array.Empty<Basis>();  // joint axes in the child body's frame, this activation
		private (AngleRange Twist, AngleRange SwingY, AngleRange SwingZ)[] _limits = Array.Empty<(AngleRange, AngleRange, AngleRange)>();

		/// <summary>True between <see cref="Activate"/> and <see cref="Deactivate"/>.</summary>
		public bool Active { get; private set; }

		public Skeleton3D Skeleton => _skeleton;

		/// <summary>The rider skeleton's final poses, after the leg IK; null without a skeleton.</summary>
		public SkeletonPoseTap PoseTap { get; private set; }

		/// <summary>Segment bodies while active, root (pelvis) first; empty otherwise.</summary>
		public IReadOnlyList<RigidBody3D> Bodies => _bodies;

		/// <summary>The pelvis body while active; null otherwise.</summary>
		public RigidBody3D Pelvis => _bodies.Count > 0 ? _bodies[0] : null;

		public override void _Ready()
		{
			// Pose the skeleton from the bodies after the board has moved and before the replay records.
			ProcessPhysicsPriority = 50;

			if (Rider == null)
			{
				GD.PushWarning($"{nameof(RiderRagdoll)}: no rider assigned.");
				return;
			}

			_riderRest = Rider.Transform;
			_skeleton = Rider.FindChildren("*", nameof(Skeleton3D), true, false).OfType<Skeleton3D>().FirstOrDefault();
			if (_skeleton == null)
			{
				GD.PushWarning($"{nameof(RiderRagdoll)}: no Skeleton3D below {Rider.Name}.");
				return;
			}

			PoseTap = new SkeletonPoseTap(_skeleton);
		}

		public override void _ExitTree()
		{
			FreeJoints();
			PoseTap?.Dispose();
			PoseTap = null;
		}

		public override void _PhysicsProcess(double delta)
		{
			if (Active)
			{
				Flail((float)delta);
				SyncSkeleton();
			}
		}

		/// <summary>
		/// Turns the rider into the ragdoll. <paramref name="velocityBefore"/> and
		/// <paramref name="velocityAfter"/> are the board's velocities before and after the impact;
		/// <paramref name="board"/>, when given, never collides with the bodies.
		/// </summary>
		public void Activate(Vector3 velocityBefore, Vector3 velocityAfter, PhysicsBody3D board = null)
		{
			if (Active || !EnsureRig())
			{
				return;
			}

			// The pose last shown, with the leg IK applied, becomes the skeleton's own pose: the
			// animation and the IK stop, and the bodies start from it.
			float[] pose = PoseTap.Poses.ToArray();
			_poseBeforeCrash = pose;
			StopAnimation();
			SkeletonPoseTap.Apply(_skeleton, pose);

			Transform3D[] boneGlobals = BoneGlobals(pose);
			Transform3D skeletonWorld = _skeleton.GlobalTransform.Orthonormalized();
			_skeletonInRider = Rider.GlobalTransform.AffineInverse() * skeletonWorld;
			_pelvisPose = boneGlobals[_rig.SegmentBone[0]];
			Rider.TopLevel = true;

			int count = _rig.SegmentBone.Length;
			_carry = new Transform3D[count];
			_globals = new Transform3D[count];
			for (int k = 1; k < count; k++)
			{
				int parentBone = _rig.BoneParent[_rig.SegmentBone[k]];
				_carry[k] = boneGlobals[_rig.SegmentBone[_rig.ParentSegment[k]]].AffineInverse() * boneGlobals[parentBone];
			}

			_board = board;
			CreateBodies(skeletonWorld, boneGlobals, velocityBefore, velocityAfter);
			CreateJoints();
			_flail.Start(velocityBefore.Length());
			_flailSwings = 0f;
			Active = true;
		}

		/// <summary>Removes the bodies and returns the rider to the board, its animation and IK.</summary>
		public void Deactivate()
		{
			if (!Active)
			{
				return;
			}

			Active = false;
			FreeJoints();
			foreach (RigidBody3D body in _bodies)
			{
				if (_board != null && IsInstanceValid(_board))
				{
					_board.RemoveCollisionExceptionWith(body);
				}

				RemoveChild(body);
				body.QueueFree();
			}

			_bodies.Clear();
			_board = null;

			Rider.TopLevel = false;
			Rider.Transform = _riderRest;
			SkeletonPoseTap.Apply(_skeleton, _poseBeforeCrash);
			RestartAnimation();
		}

		/// <summary>Fastest linear and angular speed of any body, and whether the physics engine has put every body to sleep.</summary>
		public void MeasureMotion(out float maxLinearSpeed, out float maxAngularSpeed, out bool allAsleep)
		{
			maxLinearSpeed = 0f;
			maxAngularSpeed = 0f;
			allAsleep = _bodies.Count > 0;
			foreach (RigidBody3D body in _bodies)
			{
				maxLinearSpeed = Mathf.Max(maxLinearSpeed, body.LinearVelocity.Length());
				maxAngularSpeed = Mathf.Max(maxAngularSpeed, body.AngularVelocity.Length());
				allAsleep &= body.Sleeping;
			}
		}

		/// <summary>
		/// Rotation of each joint's child relative to its parent now, split as the joint limits it:
		/// (twist, swing Y, swing Z) in degrees per segment; the root has no joint and reads zero.
		/// Empty while inactive.
		/// </summary>
		public Vector3[] MeasureJointAngles()
		{
			if (!Active)
			{
				return Array.Empty<Vector3>();
			}

			var angles = new Vector3[_bodies.Count];
			for (int k = 1; k < _bodies.Count; k++)
			{
				JointAngles radians = RelativeAngles(k, _bodies[_rig.ParentSegment[k]].GlobalTransform.Basis, _bodies[k].GlobalTransform.Basis);
				angles[k] = new Vector3(
					RagdollMath.RadToDeg(radians.Twist), RagdollMath.RadToDeg(radians.SwingY), RagdollMath.RadToDeg(radians.SwingZ));
			}

			return angles;
		}

		/// <summary>Lower ends of the joint limits in use, (twist, swing Y, swing Z) degrees per segment. Empty while inactive.</summary>
		public Vector3[] JointLimitsMin()
		{
			return _limits.Select(l => new Vector3(l.Twist.Min, l.SwingY.Min, l.SwingZ.Min)).ToArray();
		}

		/// <summary>Upper ends of the joint limits in use, (twist, swing Y, swing Z) degrees per segment. Empty while inactive.</summary>
		public Vector3[] JointLimitsMax()
		{
			return _limits.Select(l => new Vector3(l.Twist.Max, l.SwingY.Max, l.SwingZ.Max)).ToArray();
		}

		/// <summary>Distance between the two ends of each joint now, metres; the root reads zero. Empty while inactive.</summary>
		public float[] MeasureJointGaps()
		{
			if (!Active)
			{
				return Array.Empty<float>();
			}

			var gaps = new float[_bodies.Count];
			for (int k = 1; k < _bodies.Count; k++)
			{
				Vector3 onParent = _bodies[_rig.ParentSegment[k]].GlobalTransform * _anchorInParent[k];
				gaps[k] = onParent.DistanceTo(_bodies[k].GlobalPosition);
			}

			return gaps;
		}

		/// <summary>Bone names of the segments, root first.</summary>
		public string[] SegmentNames()
		{
			return RiderRagdollRig.Segments.Select(s => s.Bone).ToArray();
		}

		// ── Skeleton ─────────────────────────────────────────────────────────────

		/// <summary>
		/// Poses the skeleton from the bodies. The rider node moves so that the skeleton carries the
		/// root bone with the pelvis body; every other segment bone turns to its body's orientation.
		/// Bone positions keep the skeleton's bone lengths, so joint drift never stretches the mesh.
		/// </summary>
		private void SyncSkeleton()
		{
			Transform3D skeletonWorld = _bodies[0].GlobalTransform * _pelvisPose.AffineInverse();
			Rider.GlobalTransform = skeletonWorld * _skeletonInRider.AffineInverse();

			Transform3D toSkeleton = skeletonWorld.AffineInverse();
			for (int k = 0; k < _bodies.Count; k++)
			{
				_globals[k] = toSkeleton * _bodies[k].GlobalTransform;
			}

			for (int k = 1; k < _bodies.Count; k++)
			{
				Basis parentFrame = _globals[_rig.ParentSegment[k]].Basis * _carry[k].Basis;
				Basis local = (parentFrame.Inverse() * _globals[k].Basis).Orthonormalized();
				_skeleton.SetBonePoseRotation(_rig.SegmentBone[k], local.GetRotationQuaternion());
			}
		}

		private Transform3D[] BoneGlobals(ReadOnlySpan<float> pose)
		{
			var globals = new Transform3D[_rig.BoneParent.Length];
			foreach (int bone in _rig.BoneOrder)
			{
				ReadOnlySpan<float> p = pose.Slice(bone * PoseFloats.Size, PoseFloats.Size);
				var local = new Transform3D(
					new Basis(new Quaternion(p[3], p[4], p[5], p[6]).Normalized()), new Vector3(p[0], p[1], p[2]));
				int parent = _rig.BoneParent[bone];
				globals[bone] = parent >= 0 ? globals[parent] * local : local;
			}

			return globals;
		}

		private void StopAnimation()
		{
			_stoppedMixers.Clear();
			foreach (AnimationMixer mixer in Rider.FindChildren("*", nameof(AnimationMixer), true, false).OfType<AnimationMixer>())
			{
				if (mixer.Active)
				{
					mixer.Active = false;
					_stoppedMixers.Add(mixer);
				}
			}

			_stoppedModifiers.Clear();
			foreach (SkeletonModifier3D modifier in _skeleton.GetChildren().OfType<SkeletonModifier3D>())
			{
				if (modifier.Active)
				{
					modifier.Active = false;
					_stoppedModifiers.Add(modifier);
				}
			}
		}

		private void RestartAnimation()
		{
			foreach (AnimationMixer mixer in _stoppedMixers.Where(m => IsInstanceValid(m)))
			{
				mixer.Active = true;
			}

			foreach (SkeletonModifier3D modifier in _stoppedModifiers.Where(m => IsInstanceValid(m)))
			{
				modifier.Active = true;
			}

			_stoppedMixers.Clear();
			_stoppedModifiers.Clear();
		}

		// ── Bodies and joints ───────────────────────────────────────────────────

		private void CreateBodies(Transform3D skeletonWorld, Transform3D[] boneGlobals, Vector3 velocityBefore, Vector3 velocityAfter)
		{
			PhysicsMaterial material = Material ?? new PhysicsMaterial { Friction = 0.8f, Bounce = 0.05f };
			IReadOnlyList<RagdollSegmentSpec> specs = RiderRagdollRig.Segments;
			for (int k = 0; k < specs.Count; k++)
			{
				var body = new RigidBody3D
				{
					Name = "Ragdoll" + specs[k].Bone,
					Mass = Mathf.Max(TotalMass * specs[k].MassFraction, 0.1f),
					ContinuousCd = true,
					LinearDamp = LinearDamp,
					AngularDamp = AngularDamp,
					PhysicsMaterialOverride = material,
					CollisionLayer = CollisionLayer,
					CollisionMask = CollisionMask,
					Transform = (skeletonWorld * boneGlobals[_rig.SegmentBone[k]]).Orthonormalized(),
				};
				body.AddChild(new CollisionShape3D { Shape = _rig.Shapes[k], Transform = _rig.ShapeTransforms[k] });
				AddChild(body);
				RaiseInertia(body);

				Vector3 velocity = RagdollMath.LaunchVelocity(
					velocityBefore.ToNumerics(), velocityAfter.ToNumerics(), _rig.HeightFraction[k], FeetMomentumFraction).ToGodot();
				body.LinearVelocity = velocity;
				_bodies.Add(body);
			}

			// A ragdoll's segments never collide with each other or with the board; the joints keep them apart.
			for (int a = 0; a < _bodies.Count; a++)
			{
				for (int b = a + 1; b < _bodies.Count; b++)
				{
					_bodies[a].AddCollisionExceptionWith(_bodies[b]);
					_bodies[b].AddCollisionExceptionWith(_bodies[a]);
				}

				if (_board != null)
				{
					_bodies[a].AddCollisionExceptionWith(_board);
					_board.AddCollisionExceptionWith(_bodies[a]);
				}
			}
		}

		/// <summary>Raises the inertia that <paramref name="body"/> has from its hull to at least that of <see cref="MinGyrationRadius"/>, axis by axis.</summary>
		private void RaiseInertia(RigidBody3D body)
		{
			if (MinGyrationRadius <= 0f)
			{
				return;
			}

			Basis axes = body.GlobalTransform.Basis;
			Basis inverseInWorld = PhysicsServer3D.BodyGetDirectState(body.GetRid()).InverseInertiaTensor;
			Basis tensor = (axes.Inverse() * inverseInWorld * axes).Inverse();
			float least = body.Mass * MinGyrationRadius * MinGyrationRadius;
			body.Inertia = new Vector3(Mathf.Max(tensor.X.X, least), Mathf.Max(tensor.Y.Y, least), Mathf.Max(tensor.Z.Z, least));
		}

		private void CreateJoints()
		{
			IReadOnlyList<RagdollSegmentSpec> specs = RiderRagdollRig.Segments;
			_limits = new (AngleRange, AngleRange, AngleRange)[_bodies.Count];
			_limits[0] = (specs[0].Twist, specs[0].SwingY, specs[0].SwingZ);
			_anchorInParent = new Vector3[_bodies.Count];
			_jointInParent = (Basis[])_rig.JointInParent.Clone();
			_jointInChild = (Basis[])_rig.JointInChild.Clone();
			for (int k = 1; k < _bodies.Count; k++)
			{
				RigidBody3D parent = _bodies[_rig.ParentSegment[k]];
				RigidBody3D child = _bodies[k];
				Transform3D parentTransform = parent.GlobalTransform;
				Transform3D childTransform = child.GlobalTransform;

				bool hinge = specs[k].Kind == JointKind.Hinge;
				if (hinge)
				{
					// The hinge turns about the segment so that the crash pose's bend lies in its plane...
					float roll = RagdollMath.HingeRoll(
						RelativeRotation(k, parentTransform.Basis, childTransform.Basis), specs[k].FlexionSign,
						RagdollMath.DegToRad(HingeFromPoseMinDeg));
					var turn = new Basis(Vector3.Right, roll);
					_jointInParent[k] *= turn;
					_jointInChild[k] *= turn;

					// ...and the child's frame is the parent's turned by that bend, so the hinge, which
					// holds the other two rotations, starts satisfied.
					float bend = RelativeAngles(k, parentTransform.Basis, childTransform.Basis).SwingZ;
					_jointInChild[k] = childTransform.Basis.Orthonormalized().Inverse() * parentTransform.Basis.Orthonormalized()
						* _jointInParent[k] * new Basis(new Vector3(0f, 0f, 1f), bend);
				}

				// The joint sits at the child's bone; its axes are the joint frame carried by each body.
				var inParent = new Transform3D(_jointInParent[k], parentTransform.AffineInverse() * childTransform.Origin);
				var inChild = new Transform3D(_jointInChild[k], Vector3.Zero);
				_anchorInParent[k] = inParent.Origin;

				JointAngles now = RelativeAngles(k, parentTransform.Basis, childTransform.Basis);
				float margin = LimitMarginDeg;
				AngleRange twist = specs[k].Twist.Including(RagdollMath.RadToDeg(now.Twist), hinge ? 0f : margin);
				AngleRange swingY = specs[k].SwingY.Including(RagdollMath.RadToDeg(now.SwingY), hinge ? 0f : margin);
				AngleRange swingZ = specs[k].SwingZ.Including(RagdollMath.RadToDeg(now.SwingZ), margin);
				_limits[k] = (twist, swingY, swingZ);

				Rid joint = PhysicsServer3D.JointCreate();
				float friction = JointFrictionPerKg * child.Mass;
				if (hinge)
				{
					PhysicsServer3D.JointMakeHinge(joint, parent.GetRid(), inParent, child.GetRid(), inChild);
					SetHinge(joint, swingZ, friction);
				}
				else
				{
					PhysicsServer3D.JointMakeGeneric6Dof(joint, parent.GetRid(), inParent, child.GetRid(), inChild);
					SetAxis(joint, Vector3.Axis.X, twist, friction);
					SetAxis(joint, Vector3.Axis.Y, swingY, friction);
					SetAxis(joint, Vector3.Axis.Z, swingZ, friction);
				}

				PhysicsServer3D.JointDisableCollisionsBetweenBodies(joint, true);
				_joints.Add(joint);
			}
		}

		/// <summary>Limits a hinge joint's bend about its Z axis to <paramref name="allowed"/>, with joint friction.</summary>
		private static void SetHinge(Rid joint, AngleRange allowed, float friction)
		{
			RagdollMath.JointLimits(allowed, out float lower, out float upper);
			PhysicsServer3D.HingeJointSetFlag(joint, PhysicsServer3D.HingeJointFlag.UseLimit, true);
			PhysicsServer3D.HingeJointSetParam(joint, PhysicsServer3D.HingeJointParam.LimitLower, lower);
			PhysicsServer3D.HingeJointSetParam(joint, PhysicsServer3D.HingeJointParam.LimitUpper, upper);
			PhysicsServer3D.HingeJointSetFlag(joint, PhysicsServer3D.HingeJointFlag.EnableMotor, true);
			SetHingeMotor(joint, 0f, friction);
		}

		/// <summary>The child's rotation relative to its parent in joint <paramref name="k"/>'s frame, as the joint measures it, radians.</summary>
		private JointAngles RelativeAngles(int k, Basis parent, Basis child)
		{
			return RagdollMath.Measure(RelativeRotation(k, parent, child));
		}

		/// <summary>The child's rotation relative to its parent, expressed in joint <paramref name="k"/>'s frame.</summary>
		private System.Numerics.Quaternion RelativeRotation(int k, Basis parent, Basis child)
		{
			Basis frameOnParent = parent.Orthonormalized() * _jointInParent[k];
			Basis frameOnChild = child.Orthonormalized() * _jointInChild[k];
			return (frameOnParent.Inverse() * frameOnChild).GetRotationQuaternion().ToNumerics();
		}

		private static void SetAxis(Rid joint, Vector3.Axis axis, AngleRange allowed, float friction)
		{
			RagdollMath.JointLimits(allowed, out float lower, out float upper);
			PhysicsServer3D.Generic6DofJointSetFlag(joint, axis, PhysicsServer3D.G6DofJointAxisFlag.EnableLinearLimit, true);
			PhysicsServer3D.Generic6DofJointSetParam(joint, axis, PhysicsServer3D.G6DofJointAxisParam.LinearLowerLimit, 0f);
			PhysicsServer3D.Generic6DofJointSetParam(joint, axis, PhysicsServer3D.G6DofJointAxisParam.LinearUpperLimit, 0f);
			PhysicsServer3D.Generic6DofJointSetFlag(joint, axis, PhysicsServer3D.G6DofJointAxisFlag.EnableAngularLimit, true);
			PhysicsServer3D.Generic6DofJointSetParam(joint, axis, PhysicsServer3D.G6DofJointAxisParam.AngularLowerLimit, lower);
			PhysicsServer3D.Generic6DofJointSetParam(joint, axis, PhysicsServer3D.G6DofJointAxisParam.AngularUpperLimit, upper);
			PhysicsServer3D.Generic6DofJointSetFlag(joint, axis, PhysicsServer3D.G6DofJointAxisFlag.EnableMotor, true);
			SetAxisMotor(joint, axis, 0f, friction);
		}

		/// <summary>
		/// Drives the joints toward the flail's pose of this step, with less torque as the flail fades; in
		/// the end only the joints' friction is left.
		/// </summary>
		private void Flail(float dt)
		{
			if (_flail.Over)
			{
				return;
			}

			_flail.Update(Pelvis.LinearVelocity.Length(), dt);
			_flailSwings += FlailRate * dt;
			float strength = FlailStrength * _flail.Strength;
			IReadOnlyList<RagdollSegmentSpec> specs = RiderRagdollRig.Segments;
			for (int k = 1; k < _bodies.Count; k++)
			{
				Basis parent = _bodies[_rig.ParentSegment[k]].GlobalTransform.Basis;
				Basis child = _bodies[k].GlobalTransform.Basis;
				FlailJoint joint = RagdollFlail.Joints[k];
				JointAngles target = joint.Target(_flailSwings);
				float torque = (JointFrictionPerKg * _bodies[k].Mass) + (strength * joint.TorquePerKg * TotalMass);
				float share = Mathf.Min(strength, 1f);
				if (specs[k].Kind == JointKind.Hinge)
				{
					SetHingeMotor(_joints[k - 1], share * RagdollFlail.HingeRate(RelativeAngles(k, parent, child).SwingZ, target), torque);
				}
				else
				{
					Vector3 rate = share * RagdollFlail.Rate(RelativeRotation(k, parent, child), target).ToGodot();
					SetAxisMotor(_joints[k - 1], Vector3.Axis.X, rate.X, torque);
					SetAxisMotor(_joints[k - 1], Vector3.Axis.Y, rate.Y, torque);
					SetAxisMotor(_joints[k - 1], Vector3.Axis.Z, rate.Z, torque);
				}
			}
		}

		/// <summary>
		/// Turns a hinge's child at <paramref name="rate"/>, rad/s about the joint's Z axis, with at most
		/// <paramref name="torque"/>, N·m. At a rate of 0 the motor holds the joint still, which is its friction.
		/// </summary>
		private static void SetHingeMotor(Rid joint, float rate, float torque)
		{
			// Under Jolt the child turns the other way about the axis than the sign says, as with the
			// limits, and the hinge takes the torque as an impulse per physics step.
			PhysicsServer3D.HingeJointSetParam(joint, PhysicsServer3D.HingeJointParam.MotorTargetVelocity, -rate);
			PhysicsServer3D.HingeJointSetParam(joint, PhysicsServer3D.HingeJointParam.MotorMaxImpulse,
				torque / Engine.PhysicsTicksPerSecond);
		}

		/// <summary>The same for one axis of a six-DOF joint; the rate is about the axis of the child's joint frame.</summary>
		private static void SetAxisMotor(Rid joint, Vector3.Axis axis, float rate, float torque)
		{
			PhysicsServer3D.Generic6DofJointSetParam(joint, axis, PhysicsServer3D.G6DofJointAxisParam.AngularMotorTargetVelocity, -rate);
			PhysicsServer3D.Generic6DofJointSetParam(joint, axis, PhysicsServer3D.G6DofJointAxisParam.AngularMotorForceLimit, torque);
		}

		private void FreeJoints()
		{
			foreach (Rid joint in _joints)
			{
				PhysicsServer3D.FreeRid(joint);
			}

			_joints.Clear();
		}

		// ── Rig ─────────────────────────────────────────────────────────────────

		/// <summary>Bone indices, joint frames and collision shapes of the segments; built once from the rest pose.</summary>
		private sealed class Rig
		{
			public int[] SegmentBone;
			public int[] ParentSegment;
			public int[] BoneParent;
			public int[] BoneOrder;
			public Basis[] JointInParent;
			public Basis[] JointInChild;
			public float[] HeightFraction;
			public Shape3D[] Shapes;
			public Transform3D[] ShapeTransforms;
		}

		private bool EnsureRig()
		{
			if (_rig != null)
			{
				return true;
			}

			if (_rigFailed || _skeleton == null || PoseTap == null)
			{
				return false;
			}

			_rig = BuildRig();
			_rigFailed = _rig == null;
			return _rig != null;
		}

		private Rig BuildRig()
		{
			IReadOnlyList<RagdollSegmentSpec> specs = RiderRagdollRig.Segments;
			int boneCount = _skeleton.GetBoneCount();
			var boneParent = new int[boneCount];
			var restGlobal = new Transform3D[boneCount];
			for (int bone = 0; bone < boneCount; bone++)
			{
				boneParent[bone] = _skeleton.GetBoneParent(bone);
				restGlobal[bone] = _skeleton.GetBoneGlobalRest(bone).Orthonormalized();
			}

			int[] segmentBone = specs.Select(s => _skeleton.FindBone(s.Bone)).ToArray();
			int[] endBone = specs.Select(s => _skeleton.FindBone(s.EndBone)).ToArray();
			for (int k = 0; k < specs.Count; k++)
			{
				if (segmentBone[k] < 0 || endBone[k] < 0)
				{
					GD.PushError($"{nameof(RiderRagdoll)}: the skeleton has no bone {(segmentBone[k] < 0 ? specs[k].Bone : specs[k].EndBone)}.");
					return null;
				}
			}

			int[] owners = RagdollMath.SegmentOwners(boneParent, segmentBone);
			var parentSegment = new int[specs.Count];
			parentSegment[0] = -1;
			for (int k = 1; k < specs.Count; k++)
			{
				int parentBone = boneParent[segmentBone[k]];
				parentSegment[k] = parentBone >= 0 ? owners[parentBone] : -1;
				if (parentSegment[k] != specs[k].Parent)
				{
					GD.PushError($"{nameof(RiderRagdoll)}: {specs[k].Bone} hangs from segment {parentSegment[k]} in the skeleton, not {specs[k].Parent}.");
					return null;
				}
			}

			int[] axisBones =
			{
				_skeleton.FindBone(RiderRagdollRig.HipsBone), _skeleton.FindBone(RiderRagdollRig.NeckBone),
				_skeleton.FindBone(RiderRagdollRig.LeftThighBone), _skeleton.FindBone(RiderRagdollRig.RightThighBone),
			};
			if (axisBones.Any(b => b < 0))
			{
				GD.PushError($"{nameof(RiderRagdoll)}: the skeleton lacks a bone that sets the rider's axes.");
				return null;
			}

			RagdollMath.BodyAxes(
				restGlobal[axisBones[0]].Origin.ToNumerics(), restGlobal[axisBones[1]].Origin.ToNumerics(),
				restGlobal[axisBones[2]].Origin.ToNumerics(), restGlobal[axisBones[3]].Origin.ToNumerics(),
				out System.Numerics.Vector3 up, out System.Numerics.Vector3 right, out System.Numerics.Vector3 forward);

			var rig = new Rig
			{
				SegmentBone = segmentBone,
				ParentSegment = parentSegment,
				BoneParent = boneParent,
				BoneOrder = ParentsFirst(boneParent),
				JointInParent = new Basis[specs.Count],
				JointInChild = new Basis[specs.Count],
				HeightFraction = new float[specs.Count],
			};

			rig.JointInParent[0] = Basis.Identity;
			rig.JointInChild[0] = Basis.Identity;
			for (int k = 1; k < specs.Count; k++)
			{
				System.Numerics.Vector3 along = (restGlobal[endBone[k]].Origin - restGlobal[segmentBone[k]].Origin).ToNumerics();
				System.Numerics.Vector3 hinge = specs[k].Hinge == JointHinge.RiderUp ? up : right;
				JointFrame frame = RagdollMath.Frame(along, hinge, forward);
				var joint = new Basis(frame.X.ToGodot(), frame.Y.ToGodot(), frame.Z.ToGodot());
				rig.JointInParent[k] = restGlobal[segmentBone[parentSegment[k]]].Basis.Inverse() * joint;
				rig.JointInChild[k] = restGlobal[segmentBone[k]].Basis.Inverse() * joint;
			}

			float[] heights = segmentBone.Select(b => System.Numerics.Vector3.Dot(restGlobal[b].Origin.ToNumerics(), up)).ToArray();
			float low = heights.Min();
			float high = heights.Max();
			for (int k = 0; k < specs.Count; k++)
			{
				rig.HeightFraction[k] = high > low ? (heights[k] - low) / (high - low) : 1f;
			}

			(rig.Shapes, rig.ShapeTransforms) = BuildShapes(segmentBone, endBone, owners, restGlobal);
			return rig;
		}

		/// <summary>
		/// A convex hull per segment around the rest-pose mesh vertices it owns, in the segment bone's
		/// frame; a capsule along the segment where too few vertices are found.
		/// </summary>
		private (Shape3D[] Shapes, Transform3D[] Transforms) BuildShapes(int[] segmentBone, int[] endBone, int[] owners, Transform3D[] restGlobal)
		{
			int count = segmentBone.Length;
			var clouds = new List<System.Numerics.Vector3>[count];
			for (int k = 0; k < count; k++)
			{
				clouds[k] = new List<System.Numerics.Vector3>();
			}

			MeshInstance3D meshInstance = _skeleton.FindChildren("*", nameof(MeshInstance3D), true, false)
				.OfType<MeshInstance3D>()
				.FirstOrDefault(m => m.Skin != null && m.Mesh != null);
			if (meshInstance != null)
			{
				CollectVertices(meshInstance, owners, segmentBone, restGlobal, clouds);
			}

			System.Numerics.Vector3[] directions = HullSampler.FibonacciSphere(HullDirections);
			var shapes = new Shape3D[count];
			var transforms = new Transform3D[count];
			for (int k = 0; k < count; k++)
			{
				List<System.Numerics.Vector3> cloud = clouds[k];
				if (cloud.Count >= 8)
				{
					System.Numerics.Vector3 center = System.Numerics.Vector3.Zero;
					foreach (System.Numerics.Vector3 p in cloud)
					{
						center += p;
					}

					center /= cloud.Count;
					List<int> corners = HullSampler.ExtremePoints(cloud, directions);
					shapes[k] = new ConvexPolygonShape3D { Points = corners.Select(i => (cloud[i] - center).ToGodot()).ToArray() };
					transforms[k] = new Transform3D(Basis.Identity, center.ToGodot());
				}
				else
				{
					// A capsule from the bone to its end bone, in the bone's frame.
					Vector3 end = restGlobal[segmentBone[k]].AffineInverse() * restGlobal[endBone[k]].Origin;
					float length = Mathf.Max(end.Length(), 0.05f);
					float radius = Mathf.Clamp(length * 0.25f, 0.03f, 0.12f);
					Vector3 axis = end.LengthSquared() > 1e-8f ? end.Normalized() : Vector3.Up;
					shapes[k] = new CapsuleShape3D { Radius = radius, Height = Mathf.Max(length + (2f * radius), 2f * radius) };
					transforms[k] = new Transform3D(RotationFromUp(axis), end * 0.5f);
				}
			}

			return (shapes, transforms);
		}

		private void CollectVertices(MeshInstance3D meshInstance, int[] owners, int[] segmentBone, Transform3D[] restGlobal,
			List<System.Numerics.Vector3>[] clouds)
		{
			// Skin each vertex with its strongest bind exactly as the renderer does at rest, then
			// express it in the frame of the segment that owns that bind's bone.
			Skin skin = meshInstance.Skin;
			int bindCount = skin.GetBindCount();
			var bindOwner = new int[bindCount];
			var bindToSegment = new Transform3D[bindCount];
			for (int i = 0; i < bindCount; i++)
			{
				int bone = skin.GetBindBone(i);
				if (bone < 0)
				{
					bone = _skeleton.FindBone(skin.GetBindName(i));
				}

				bindOwner[i] = bone >= 0 ? owners[bone] : -1;
				if (bindOwner[i] >= 0)
				{
					Transform3D toSkeleton = _skeleton.GetBoneGlobalRest(bone) * skin.GetBindPose(i);
					bindToSegment[i] = restGlobal[segmentBone[bindOwner[i]]].AffineInverse() * toSkeleton;
				}
			}

			Mesh mesh = meshInstance.Mesh;
			for (int surface = 0; surface < mesh.GetSurfaceCount(); surface++)
			{
				Godot.Collections.Array arrays = mesh.SurfaceGetArrays(surface);
				if (arrays == null || arrays.Count <= (int)Mesh.ArrayType.Weights)
				{
					continue;
				}

				Vector3[] vertices = arrays[(int)Mesh.ArrayType.Vertex].AsVector3Array();
				Variant bonesVariant = arrays[(int)Mesh.ArrayType.Bones];
				int[] binds = bonesVariant.VariantType == Variant.Type.PackedFloat32Array
					? bonesVariant.AsFloat32Array().Select(f => (int)f).ToArray()
					: bonesVariant.AsInt32Array();
				float[] weights = arrays[(int)Mesh.ArrayType.Weights].AsFloat32Array();
				if (vertices == null || vertices.Length == 0 || binds == null || weights == null
					|| binds.Length != weights.Length || binds.Length % vertices.Length != 0)
				{
					continue;
				}

				int perVertex = binds.Length / vertices.Length;
				for (int v = 0; v < vertices.Length; v++)
				{
					int best = -1;
					float bestWeight = 0f;
					for (int j = 0; j < perVertex; j++)
					{
						float weight = weights[(v * perVertex) + j];
						if (weight > bestWeight)
						{
							bestWeight = weight;
							best = binds[(v * perVertex) + j];
						}
					}

					if (best < 0 || best >= bindCount || bindOwner[best] < 0)
					{
						continue;
					}

					clouds[bindOwner[best]].Add((bindToSegment[best] * vertices[v]).ToNumerics());
				}
			}
		}

		private static int[] ParentsFirst(int[] boneParent)
		{
			var order = new List<int>(boneParent.Length);
			var placed = new bool[boneParent.Length];
			while (order.Count < boneParent.Length)
			{
				int added = 0;
				for (int bone = 0; bone < boneParent.Length; bone++)
				{
					int parent = boneParent[bone];
					if (!placed[bone] && (parent < 0 || placed[parent]))
					{
						placed[bone] = true;
						order.Add(bone);
						added++;
					}
				}

				if (added == 0)
				{
					break; // a cycle; cannot happen in a valid skeleton
				}
			}

			return order.ToArray();
		}

		/// <summary>A rotation that turns +Y onto <paramref name="direction"/>.</summary>
		private static Basis RotationFromUp(Vector3 direction)
		{
			Vector3 axis = Vector3.Up.Cross(direction);
			float sin = axis.Length();
			float cos = Vector3.Up.Dot(direction);
			if (sin < 1e-6f)
			{
				return cos > 0f ? Basis.Identity : new Basis(Vector3.Right, Mathf.Pi);
			}

			return new Basis(axis / sin, Mathf.Atan2(sin, cos));
		}
	}
}
