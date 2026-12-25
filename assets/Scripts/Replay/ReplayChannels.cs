using System;
using System.Collections.Generic;
using System.Linq;
using Godot;
using HillBomb3d.Rider;

namespace HillBomb3d.Replay
{
	/// <summary>The frames of a replay and whether they are still being recorded.</summary>
	public sealed class ReplayRecording
	{
		public ReplayRecording(int stride, int capacity)
		{
			Buffer = new ReplayBuffer(stride, capacity);
		}

		public ReplayBuffer Buffer { get; }

		/// <summary>True while a frame is added every physics step; only then may channels amend the newest frame.</summary>
		public bool Recording { get; set; }

		/// <summary>
		/// Overwrites floats of the newest frame, at <paramref name="offset"/>, with values that became
		/// known after it was captured, such as the bone poses of the skeleton update that followed.
		/// </summary>
		public void Amend(int offset, ReadOnlySpan<float> values)
		{
			if (!Recording || Buffer.Count == 0)
			{
				return;
			}

			values.CopyTo(Buffer.Last().Slice(offset, values.Length));
		}
	}

	/// <summary>
	/// A part of the scene recorded in every replay frame, as <see cref="Stride"/> floats at
	/// <see cref="Offset"/>. Recording calls <see cref="Capture"/> once per physics step; playback
	/// calls <see cref="Apply"/> with the two frames around the playhead.
	/// </summary>
	public abstract class ReplayChannel : IDisposable
	{
		/// <summary>Positions further apart than this in one step are a teleport, not motion, m.</summary>
		protected const float SnapDistance = 3f;

		public int Offset { get; private set; }

		public abstract int Stride { get; }

		protected ReplayRecording Recording { get; private set; }

		public void Bind(ReplayRecording recording, int offset)
		{
			Recording = recording;
			Offset = offset;
		}

		/// <summary>Writes the current state into this channel's floats of a new frame.</summary>
		public abstract void Capture(Span<float> values);

		/// <summary>Shows the state a fraction <paramref name="alpha"/> of the way from frame <paramref name="a"/> to frame <paramref name="b"/>.</summary>
		public abstract void Apply(ReadOnlySpan<float> a, ReadOnlySpan<float> b, float alpha);

		/// <summary>Called before playback: stops what would override the replayed state.</summary>
		public virtual void BeginPlayback()
		{
		}

		/// <summary>Called after playback has shown the newest frame again: undoes <see cref="BeginPlayback"/>.</summary>
		public virtual void EndPlayback()
		{
		}

		public virtual void Dispose()
		{
		}

		protected static void WritePose(Span<float> values, Transform3D transform)
		{
			Quaternion rotation = transform.Basis.GetRotationQuaternion();
			PoseFloats.Write(
				values,
				new System.Numerics.Vector3(transform.Origin.X, transform.Origin.Y, transform.Origin.Z),
				new System.Numerics.Quaternion(rotation.X, rotation.Y, rotation.Z, rotation.W));
		}

		protected static Transform3D ReadPose(ReadOnlySpan<float> a, ReadOnlySpan<float> b, float alpha, float snapDistance)
		{
			PoseFloats.Interpolate(a, b, alpha, snapDistance, out System.Numerics.Vector3 p, out System.Numerics.Quaternion q);
			return new Transform3D(new Basis(new Quaternion(q.X, q.Y, q.Z, q.W)), new Vector3(p.X, p.Y, p.Z));
		}

		/// <summary>Poses every bone of <paramref name="skeleton"/> between two runs of bone poses.</summary>
		protected static void ApplyBones(Skeleton3D skeleton, ReadOnlySpan<float> a, ReadOnlySpan<float> b, float alpha)
		{
			int count = Math.Min(skeleton.GetBoneCount(), a.Length / PoseFloats.Size);
			for (int bone = 0; bone < count; bone++)
			{
				int at = bone * PoseFloats.Size;
				PoseFloats.Interpolate(
					a.Slice(at, PoseFloats.Size), b.Slice(at, PoseFloats.Size), alpha, float.MaxValue,
					out System.Numerics.Vector3 p, out System.Numerics.Quaternion q);
				skeleton.SetBonePosePosition(bone, new Vector3(p.X, p.Y, p.Z));
				skeleton.SetBonePoseRotation(bone, new Quaternion(q.X, q.Y, q.Z, q.W));
			}
		}
	}

	/// <summary>
	/// The board and the rider: the board's transform, the shown tilt of the deck and pitch of the board,
	/// the rider node's transform and every rider bone's final pose. While the rider rides, the bone poses
	/// come from the skeleton update after each step; while it is a ragdoll, from the pose the ragdoll set
	/// in that step.
	/// </summary>
	public sealed class RiderReplayChannel : ReplayChannel
	{
		private const int BoardAt = 0;
		private const int DeckTiltAt = 7;
		private const int DeckPitchAt = 8;
		private const int RiderAt = 9;
		private const int BonesAt = 16;

		private readonly BoardController _board;
		private readonly RiderRagdoll _ragdoll;
		private readonly Node3D _rider;
		private readonly Skeleton3D _skeleton;
		private readonly SkeletonPoseTap _tap;
		private readonly Action<SkeletonPoseTap> _onSkeletonUpdated;

		public RiderReplayChannel(BoardController board, RiderRagdoll ragdoll)
		{
			_board = board;
			_ragdoll = ragdoll;
			_rider = ragdoll.Rider;
			_skeleton = ragdoll.Skeleton;
			_tap = ragdoll.PoseTap;
			_onSkeletonUpdated = OnSkeletonUpdated;
			_tap.Updated += _onSkeletonUpdated;
		}

		public override int Stride => BonesAt + _tap.Length;

		public override void Capture(Span<float> values)
		{
			WritePose(values.Slice(BoardAt, PoseFloats.Size), _board.GlobalTransform);
			values[DeckTiltAt] = _board.ShownDeckTilt;
			values[DeckPitchAt] = _board.ShownDeckPitch;
			WritePose(values.Slice(RiderAt, PoseFloats.Size), _rider.GlobalTransform);

			Span<float> bones = values.Slice(BonesAt, _tap.Length);
			if (_ragdoll.Active)
			{
				SkeletonPoseTap.ReadCurrent(_skeleton, bones);
			}
			else
			{
				// The last update's pose; the update after this step amends it.
				_tap.Poses.CopyTo(bones);
			}
		}

		public override void Apply(ReadOnlySpan<float> a, ReadOnlySpan<float> b, float alpha)
		{
			_board.GlobalTransform = ReadPose(a.Slice(BoardAt, PoseFloats.Size), b.Slice(BoardAt, PoseFloats.Size), alpha, SnapDistance);
			_board.ShowDeck(
				PoseFloats.Lerp(a[DeckTiltAt], b[DeckTiltAt], alpha),
				PoseFloats.Lerp(a[DeckPitchAt], b[DeckPitchAt], alpha));
			_rider.GlobalTransform = ReadPose(a.Slice(RiderAt, PoseFloats.Size), b.Slice(RiderAt, PoseFloats.Size), alpha, SnapDistance);
			ApplyBones(_skeleton, a.Slice(BonesAt, _tap.Length), b.Slice(BonesAt, _tap.Length), alpha);
		}

		public override void Dispose()
		{
			_tap.Updated -= _onSkeletonUpdated;
		}

		private void OnSkeletonUpdated(SkeletonPoseTap tap)
		{
			if (!_ragdoll.Active)
			{
				Recording?.Amend(Offset + BonesAt, tap.Poses);
			}
		}
	}

	/// <summary>
	/// Bodies that move rigidly, such as cars and movable obstacles: each one's visibility and
	/// transform. Cars move by physics-synchronised transforms, which a paused physics server never
	/// applies, so playback moves them directly.
	/// </summary>
	public sealed class RigidActorReplayChannel : ReplayChannel
	{
		private const int PerActor = 1 + PoseFloats.Size;

		private readonly Node3D[] _actors;
		private readonly bool[] _syncedToPhysics;

		public RigidActorReplayChannel(IEnumerable<Node3D> actors)
		{
			_actors = actors.ToArray();
			_syncedToPhysics = new bool[_actors.Length];
		}

		public int ActorCount => _actors.Length;

		public override int Stride => _actors.Length * PerActor;

		public override void Capture(Span<float> values)
		{
			for (int i = 0; i < _actors.Length; i++)
			{
				Span<float> actor = values.Slice(i * PerActor, PerActor);
				actor[0] = _actors[i].Visible ? 1f : 0f;
				WritePose(actor.Slice(1), _actors[i].GlobalTransform);
			}
		}

		public override void Apply(ReadOnlySpan<float> a, ReadOnlySpan<float> b, float alpha)
		{
			for (int i = 0; i < _actors.Length; i++)
			{
				ReadOnlySpan<float> before = a.Slice(i * PerActor, PerActor);
				ReadOnlySpan<float> after = b.Slice(i * PerActor, PerActor);
				ReadOnlySpan<float> shown = alpha < 0.5f ? before : after;
				bool visible = shown[0] > 0.5f;
				_actors[i].Visible = visible;
				if (!visible)
				{
					continue;
				}

				bool bothVisible = before[0] > 0.5f && after[0] > 0.5f;
				_actors[i].GlobalTransform = bothVisible
					? ReadPose(before.Slice(1), after.Slice(1), alpha, SnapDistance)
					: ReadPose(shown.Slice(1), shown.Slice(1), 0f, SnapDistance);
			}
		}

		public override void BeginPlayback()
		{
			for (int i = 0; i < _actors.Length; i++)
			{
				if (_actors[i] is AnimatableBody3D body)
				{
					_syncedToPhysics[i] = body.SyncToPhysics;
					body.SyncToPhysics = false;
				}
			}
		}

		public override void EndPlayback()
		{
			for (int i = 0; i < _actors.Length; i++)
			{
				if (_actors[i] is AnimatableBody3D body && IsValid(body))
				{
					body.SyncToPhysics = _syncedToPhysics[i];
				}
			}
		}

		private static bool IsValid(GodotObject node)
		{
			return GodotObject.IsInstanceValid(node);
		}
	}

	/// <summary>
	/// Characters with a skeleton, such as pedestrians: each one's visibility, transform and final
	/// bone poses, which include a ragdoll's physical bones. During playback the skeleton modifiers
	/// have no influence, so the replayed poses show as recorded.
	/// </summary>
	public sealed class SkinnedActorReplayChannel : ReplayChannel
	{
		private readonly Node3D[] _actors;
		private readonly SkeletonPoseTap[] _taps;
		private readonly int[] _actorAt;
		private readonly Action<SkeletonPoseTap>[] _onSkeletonUpdated;
		private readonly List<(SkeletonModifier3D Modifier, float Influence)> _mutedModifiers =
			new List<(SkeletonModifier3D Modifier, float Influence)>();
		private readonly int _stride;

		public SkinnedActorReplayChannel(IEnumerable<Node3D> actors)
		{
			var kept = new List<(Node3D Actor, Skeleton3D Skeleton)>();
			foreach (Node3D actor in actors)
			{
				Skeleton3D skeleton = actor.FindChildren("*", nameof(Skeleton3D), true, false).OfType<Skeleton3D>().FirstOrDefault();
				if (skeleton != null)
				{
					kept.Add((actor, skeleton));
				}
			}

			_actors = kept.Select(k => k.Actor).ToArray();
			_taps = kept.Select(k => new SkeletonPoseTap(k.Skeleton)).ToArray();
			_actorAt = new int[_actors.Length];
			_onSkeletonUpdated = new Action<SkeletonPoseTap>[_actors.Length];
			int at = 0;
			for (int i = 0; i < _actors.Length; i++)
			{
				_actorAt[i] = at;
				at += 1 + PoseFloats.Size + _taps[i].Length;
				int bonesAt = _actorAt[i] + 1 + PoseFloats.Size;
				_onSkeletonUpdated[i] = tap => Recording?.Amend(Offset + bonesAt, tap.Poses);
				_taps[i].Updated += _onSkeletonUpdated[i];
			}

			_stride = at;
		}

		public int ActorCount => _actors.Length;

		public override int Stride => _stride;

		public override void Capture(Span<float> values)
		{
			for (int i = 0; i < _actors.Length; i++)
			{
				Span<float> actor = values.Slice(_actorAt[i], 1 + PoseFloats.Size + _taps[i].Length);
				actor[0] = _actors[i].Visible ? 1f : 0f;
				WritePose(actor.Slice(1, PoseFloats.Size), _actors[i].GlobalTransform);
				_taps[i].Poses.CopyTo(actor.Slice(1 + PoseFloats.Size));
			}
		}

		public override void Apply(ReadOnlySpan<float> a, ReadOnlySpan<float> b, float alpha)
		{
			for (int i = 0; i < _actors.Length; i++)
			{
				int length = 1 + PoseFloats.Size + _taps[i].Length;
				ReadOnlySpan<float> before = a.Slice(_actorAt[i], length);
				ReadOnlySpan<float> after = b.Slice(_actorAt[i], length);
				ReadOnlySpan<float> shown = alpha < 0.5f ? before : after;
				bool visible = shown[0] > 0.5f;
				_actors[i].Visible = visible;
				if (!visible)
				{
					continue;
				}

				bool bothVisible = before[0] > 0.5f && after[0] > 0.5f;
				ReadOnlySpan<float> from = bothVisible ? before : shown;
				ReadOnlySpan<float> to = bothVisible ? after : shown;
				_actors[i].GlobalTransform = ReadPose(from.Slice(1, PoseFloats.Size), to.Slice(1, PoseFloats.Size), alpha, SnapDistance);
				ApplyBones(_taps[i].Skeleton, from.Slice(1 + PoseFloats.Size), to.Slice(1 + PoseFloats.Size), alpha);
			}
		}

		public override void BeginPlayback()
		{
			_mutedModifiers.Clear();
			foreach (SkeletonPoseTap tap in _taps)
			{
				foreach (SkeletonModifier3D modifier in tap.Skeleton.GetChildren().OfType<SkeletonModifier3D>())
				{
					_mutedModifiers.Add((modifier, modifier.Influence));
					modifier.Influence = 0f;
				}
			}
		}

		public override void EndPlayback()
		{
			foreach ((SkeletonModifier3D modifier, float influence) in _mutedModifiers)
			{
				if (GodotObject.IsInstanceValid(modifier))
				{
					modifier.Influence = influence;
				}
			}

			_mutedModifiers.Clear();
		}

		public override void Dispose()
		{
			for (int i = 0; i < _taps.Length; i++)
			{
				_taps[i].Updated -= _onSkeletonUpdated[i];
				_taps[i].Dispose();
			}
		}
	}
}
