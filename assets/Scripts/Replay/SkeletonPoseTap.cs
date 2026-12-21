using System;
using Godot;

namespace HillBomb3d.Replay
{
	/// <summary>
	/// Keeps a copy of a skeleton's final bone poses: the local poses after its modifiers (leg IK,
	/// physical bones) have run. A skeleton holds those poses only while it updates and restores the
	/// unmodified ones afterwards, so they are read when it emits <c>skeleton_updated</c>.
	/// Each bone takes <see cref="PoseFloats.Size"/> floats, in bone order.
	/// </summary>
	public sealed class SkeletonPoseTap : IDisposable
	{
		private readonly Action _onSkeletonUpdated;
		private readonly float[] _poses;
		private bool _connected;

		public SkeletonPoseTap(Skeleton3D skeleton)
		{
			Skeleton = skeleton;
			BoneCount = skeleton.GetBoneCount();
			_poses = new float[BoneCount * PoseFloats.Size];
			Read();
			_onSkeletonUpdated = OnSkeletonUpdated;
			skeleton.SkeletonUpdated += _onSkeletonUpdated;
			_connected = true;
		}

		/// <summary>Raised after each skeleton update, once the new poses are copied.</summary>
		public event Action<SkeletonPoseTap> Updated;

		public Skeleton3D Skeleton { get; }

		public int BoneCount { get; }

		/// <summary>Floats of all bone poses.</summary>
		public int Length => _poses.Length;

		/// <summary>The final poses of the last update; until the first update, the poses when the tap was made.</summary>
		public ReadOnlySpan<float> Poses => _poses;

		/// <summary>Writes poses, <see cref="PoseFloats.Size"/> floats per bone, into the skeleton's bones.</summary>
		public static void Apply(Skeleton3D skeleton, ReadOnlySpan<float> poses)
		{
			int count = Math.Min(skeleton.GetBoneCount(), poses.Length / PoseFloats.Size);
			for (int bone = 0; bone < count; bone++)
			{
				ReadOnlySpan<float> pose = poses.Slice(bone * PoseFloats.Size, PoseFloats.Size);
				skeleton.SetBonePosePosition(bone, new Vector3(pose[0], pose[1], pose[2]));
				skeleton.SetBonePoseRotation(bone, new Quaternion(pose[3], pose[4], pose[5], pose[6]).Normalized());
			}
		}

		/// <summary>Writes the skeleton's current local bone poses into <paramref name="poses"/>.</summary>
		public static void ReadCurrent(Skeleton3D skeleton, Span<float> poses)
		{
			int count = Math.Min(skeleton.GetBoneCount(), poses.Length / PoseFloats.Size);
			for (int bone = 0; bone < count; bone++)
			{
				Vector3 position = skeleton.GetBonePosePosition(bone);
				Quaternion rotation = skeleton.GetBonePoseRotation(bone);
				Span<float> pose = poses.Slice(bone * PoseFloats.Size, PoseFloats.Size);
				pose[0] = position.X;
				pose[1] = position.Y;
				pose[2] = position.Z;
				pose[3] = rotation.X;
				pose[4] = rotation.Y;
				pose[5] = rotation.Z;
				pose[6] = rotation.W;
			}
		}

		public void Dispose()
		{
			if (_connected && GodotObject.IsInstanceValid(Skeleton))
			{
				Skeleton.SkeletonUpdated -= _onSkeletonUpdated;
			}

			_connected = false;
		}

		private void OnSkeletonUpdated()
		{
			Read();
			Updated?.Invoke(this);
		}

		private void Read()
		{
			ReadCurrent(Skeleton, _poses);
		}
	}
}
