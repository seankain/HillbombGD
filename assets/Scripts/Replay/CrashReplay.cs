using System;
using System.Collections.Generic;
using System.Linq;
using Godot;
using HillBomb3d.Rider;

namespace HillBomb3d.Replay
{
	/// <summary>
	/// Crash replay. While the player rides, every physics step of the last
	/// <see cref="PreCrashSeconds"/> is kept: the board, the rider's pose, and the cars and pedestrians
	/// around. After a crash the recording goes on while the rider falls as a ragdoll, until the
	/// ragdoll comes to rest or <see cref="MaxFallSeconds"/> pass. Then the game pauses and the
	/// recording plays in a loop, seen through <see cref="SpectatorCamera"/>, until the player resets
	/// (the Reset action), which also ends a fall early. Until the player looks or moves, the camera
	/// follows the rider's hips from behind, along the way the board travelled into the crash.
	/// </summary>
	/// <remarks>
	/// The node runs while the game is paused. Recording runs after the board and the ragdoll have
	/// moved in a physics step. Bone poses that skeleton modifiers produce (the rider's leg IK, a
	/// pedestrian's physical bones) only exist during the skeleton update that follows the step, so
	/// the channels amend the newest frame then.
	/// </remarks>
	[GlobalClass]
	public partial class CrashReplay : Node
	{
		public enum ReplayState
		{
			/// <summary>Riding: the last <see cref="PreCrashSeconds"/> are kept.</summary>
			Riding,

			/// <summary>After a crash: recording until the ragdoll rests.</summary>
			Falling,

			/// <summary>The game is paused and the recording loops.</summary>
			Replaying,
		}

		[Export] public BoardController Board;
		[Export] public RiderRagdoll Ragdoll;
		[Export] public FreeFlyCamera SpectatorCamera;
		[Export] public ReplayHud Hud;

		[ExportGroup("Recording")]
		/// <summary>Seconds of riding before the crash that the replay shows.</summary>
		[Export] public float PreCrashSeconds = 4f;
		/// <summary>Longest fall recorded after the crash; the replay starts then even if the ragdoll still moves.</summary>
		[Export] public float MaxFallSeconds = 10f;
		/// <summary>Records the cars in the group "MovableObstacles".</summary>
		[Export] public bool RecordTraffic = true;
		/// <summary>Records the pedestrians in the group "MovableObstacles".</summary>
		[Export] public bool RecordPedestrians = true;

		[ExportGroup("Rest")]
		/// <summary>The ragdoll is at rest when no part moves faster than this, m/s...</summary>
		[Export] public float RestLinearSpeed = 0.3f;
		/// <summary>...nor turns faster than this, rad/s...</summary>
		[Export] public float RestAngularSpeed = 1.5f;
		/// <summary>...for this long, s.</summary>
		[Export] public float RestSeconds = 0.75f;
		/// <summary>Shortest fall before the replay may start, s.</summary>
		[Export] public float MinFallSeconds = 1.5f;

		[ExportGroup("Playback")]
		/// <summary>Seconds the last frame stays on screen before the replay starts over.</summary>
		[Export] public float LoopHoldSeconds = 1f;

		private readonly List<ReplayChannel> _channels = new List<ReplayChannel>();
		private readonly ReplayPlayhead _playhead = new ReplayPlayhead();
		private readonly RestDetector _rest = new RestDetector();
		private ReplayRecording _recording;
		private double _tickSeconds = 1.0 / 60.0;
		private int _preCrashFrames = 1;
		private Camera3D _cameraBeforeReplay;
		private int _hipsBone = -1;
		private Vector3 _crashHeading; // the board's velocity before the impact

		public ReplayState State { get; private set; } = ReplayState.Riding;

		/// <summary><see cref="State"/> as text, for scripts and tools.</summary>
		public string StateName => State.ToString();

		/// <summary>Recorded frames, one per physics step.</summary>
		public int FrameCount => _recording?.Buffer.Count ?? 0;

		/// <summary>Seconds from the first to the last recorded frame.</summary>
		public double RecordedSeconds => _recording?.Buffer.Duration(_tickSeconds) ?? 0.0;

		/// <summary>Physics tick of the oldest recorded frame.</summary>
		public long FirstRecordedTick => _recording?.Buffer.FirstTick ?? 0;

		/// <summary>Physics tick of the newest recorded frame; ticks count from the first frame since the last respawn.</summary>
		public long LastRecordedTick => _recording?.Buffer.LastTick ?? -1;

		/// <summary>Recorded tick the replay shows, with a fraction between two frames.</summary>
		public double PlaybackTick => _playhead.Tick;

		/// <summary>Seconds of the replay shown so far in the current loop.</summary>
		public double PlaybackSeconds => _playhead.Elapsed(_tickSeconds);

		/// <summary>Times the replay has started over.</summary>
		public int Loops => _playhead.Loops;

		/// <summary>True when the fall ended at <see cref="MaxFallSeconds"/> rather than at rest.</summary>
		public bool FallTimedOut => _rest.TimedOut;

		public bool PlaybackPaused => _playhead.Paused;

		/// <summary>Cars and pedestrians recorded.</summary>
		public int RecordedActorCount { get; private set; }

		public override void _Ready()
		{
			// Playback and its controls run while the rest of the game is paused.
			ProcessMode = ProcessModeEnum.Always;
			// Record after the board (0) and the ragdoll (50) have moved in a physics step.
			ProcessPhysicsPriority = 100;

			Board ??= GetParent() as BoardController;
			if (Board == null)
			{
				GD.PushWarning($"{nameof(CrashReplay)}: no board assigned; crashes are not replayed.");
				return;
			}

			Ragdoll ??= Board.GetChildren().OfType<RiderRagdoll>().FirstOrDefault();
			_tickSeconds = 1.0 / Engine.PhysicsTicksPerSecond;
			Board.HoldBailUntilRespawn = true;
			Board.Crashed += OnBoardCrashed;
			Board.PlayerRespawned += OnPlayerRespawned;
		}

		public override void _ExitTree()
		{
			if (Board != null && IsInstanceValid(Board))
			{
				Board.Crashed -= OnBoardCrashed;
				Board.PlayerRespawned -= OnPlayerRespawned;
			}

			if (State == ReplayState.Replaying && IsInsideTree())
			{
				GetTree().Paused = false;
			}

			foreach (ReplayChannel channel in _channels)
			{
				channel.Dispose();
			}

			_channels.Clear();
		}

		public override void _PhysicsProcess(double delta)
		{
			if (Board == null)
			{
				return;
			}

			if (_recording == null)
			{
				Initialize();
			}

			switch (State)
			{
				case ReplayState.Riding:
					if (!GetTree().Paused)
					{
						Capture();
					}

					break;
				case ReplayState.Falling:
					Capture();
					UpdateFall(delta);
					break;
			}
		}

		public override void _Process(double delta)
		{
			if (State == ReplayState.Replaying)
			{
				int loops = _playhead.Loops;
				_playhead.Advance(delta, _tickSeconds);
				ShowTick(_playhead.Tick);
				if (_playhead.Loops != loops)
				{
					// The rider is back where the replay starts: a following camera cuts there with it.
					SpectatorCamera?.CutFollow();
				}

				Hud?.ShowReplay(_playhead.Elapsed(_tickSeconds), _playhead.Length(_tickSeconds), _playhead.Paused);
			}
		}

		public override void _Input(InputEvent @event)
		{
			if (State == ReplayState.Riding || Board == null)
			{
				return;
			}

			if (@event.IsActionPressed("Reset"))
			{
				// Handled here, before the board sees it; the board ignores input while bailing.
				GetViewport().SetInputAsHandled();
				ResetRun();
			}
			else if (State == ReplayState.Replaying && @event.IsActionPressed("ReplayPause"))
			{
				GetViewport().SetInputAsHandled();
				_playhead.Paused = !_playhead.Paused;
			}
		}

		/// <summary>Ends the fall or the replay and respawns the rider, as the Reset action does.</summary>
		public void ResetRun()
		{
			if (Board == null)
			{
				return;
			}

			EndReplay();
			State = ReplayState.Riding;
			Board.Respawn();
		}

		/// <summary>Starts the replay now, as when the ragdoll comes to rest.</summary>
		public void StartReplay()
		{
			if (State == ReplayState.Replaying || _recording == null || _recording.Buffer.Count == 0)
			{
				return;
			}

			State = ReplayState.Replaying;
			_recording.Recording = false;
			_playhead.HoldSeconds = LoopHoldSeconds;
			_playhead.Start(_recording.Buffer.FirstTick, _recording.Buffer.LastTick);
			foreach (ReplayChannel channel in _channels)
			{
				channel.BeginPlayback();
			}

			_cameraBeforeReplay = GetViewport().GetCamera3D();
			GetTree().Paused = true;
			if (SpectatorCamera != null)
			{
				SpectatorCamera.Begin(_cameraBeforeReplay);
				Func<Vector3?> rider = _hipsBone >= 0 ? RiderFocus : null;
				SpectatorCamera.Follow(rider, _crashHeading);
			}

			ShowTick(_playhead.Tick);
			Hud?.ShowReplay(0.0, _playhead.Length(_tickSeconds), false);
		}

		private void Initialize()
		{
			if (Ragdoll?.PoseTap != null)
			{
				_channels.Add(new RiderReplayChannel(Board, Ragdoll));
				_hipsBone = Ragdoll.Skeleton.FindBone(RiderRagdollRig.HipsBone);
			}
			else
			{
				GD.PushWarning($"{nameof(CrashReplay)}: no rider ragdoll; the rider is not recorded.");
			}

			List<Node3D> obstacles = GetTree().GetNodesInGroup("MovableObstacles").OfType<Node3D>().ToList();
			if (RecordTraffic)
			{
				var cars = new RigidActorReplayChannel(obstacles.OfType<NpcCar>());
				RecordedActorCount += cars.ActorCount;
				_channels.Add(cars);
			}

			if (RecordPedestrians)
			{
				var pedestrians = new SkinnedActorReplayChannel(obstacles.OfType<MobileNpc>());
				RecordedActorCount += pedestrians.ActorCount;
				_channels.Add(pedestrians);
			}

			int stride = 0;
			foreach (ReplayChannel channel in _channels)
			{
				stride += channel.Stride;
			}

			_preCrashFrames = Math.Max(2, (int)Math.Ceiling(PreCrashSeconds / _tickSeconds) + 1);
			int capacity = _preCrashFrames + Math.Max(2, (int)Math.Ceiling(MaxFallSeconds / _tickSeconds) + 1);
			_recording = new ReplayRecording(Math.Max(stride, 1), capacity) { Recording = true };
			_recording.Buffer.Limit = _preCrashFrames;

			int offset = 0;
			foreach (ReplayChannel channel in _channels)
			{
				channel.Bind(_recording, offset);
				offset += channel.Stride;
			}
		}

		private void Capture()
		{
			Span<float> frame = _recording.Buffer.Append();
			foreach (ReplayChannel channel in _channels)
			{
				channel.Capture(frame.Slice(channel.Offset, channel.Stride));
			}
		}

		private void UpdateFall(double delta)
		{
			float linear;
			float angular;
			bool asleep;
			if (Ragdoll != null && Ragdoll.Active)
			{
				Ragdoll.MeasureMotion(out linear, out angular, out asleep);
			}
			else
			{
				linear = Board.Velocity.Length();
				angular = 0f;
				asleep = false;
			}

			if (_rest.Update(linear, angular, asleep, delta))
			{
				StartReplay();
			}
		}

		private void ShowTick(double tick)
		{
			ReplayBuffer buffer = _recording.Buffer;
			long index = (long)Math.Floor(tick);
			float alpha = (float)(tick - index);
			ReadOnlySpan<float> a = buffer.Frame(index);
			ReadOnlySpan<float> b = buffer.Frame(index + 1);
			foreach (ReplayChannel channel in _channels)
			{
				channel.Apply(a.Slice(channel.Offset, channel.Stride), b.Slice(channel.Offset, channel.Stride), alpha);
			}
		}

		/// <summary>The rider's hips in world space, as the replay shows them; null without the rider's skeleton.</summary>
		private Vector3? RiderFocus()
		{
			Skeleton3D skeleton = Ragdoll?.Skeleton;
			if (skeleton == null || !IsInstanceValid(skeleton) || _hipsBone < 0)
			{
				return null;
			}

			return skeleton.GlobalTransform * skeleton.GetBoneGlobalPose(_hipsBone).Origin;
		}

		/// <summary>Leaves the replay with the scene as it was when the replay started, and unpauses.</summary>
		private void EndReplay()
		{
			if (State != ReplayState.Replaying)
			{
				return;
			}

			ShowTick(_recording.Buffer.LastTick);
			foreach (ReplayChannel channel in _channels)
			{
				channel.EndPlayback();
			}

			SpectatorCamera?.End();
			if (_cameraBeforeReplay != null && IsInstanceValid(_cameraBeforeReplay))
			{
				_cameraBeforeReplay.MakeCurrent();
			}

			_cameraBeforeReplay = null;
			GetTree().Paused = false;
			State = ReplayState.Riding;
		}

		private void OnBoardCrashed(object sender, BoardCrashedEventArgs e)
		{
			if (_recording == null)
			{
				Initialize();
			}

			State = ReplayState.Falling;
			_crashHeading = e.VelocityBefore;
			_recording.Recording = true;
			_recording.Buffer.Limit = _recording.Buffer.Capacity;
			_rest.MaxLinearSpeed = RestLinearSpeed;
			_rest.MaxAngularSpeed = RestAngularSpeed;
			_rest.StillSeconds = RestSeconds;
			_rest.MinSeconds = MinFallSeconds;
			_rest.MaxSeconds = Math.Max(MaxFallSeconds, MinFallSeconds);
			_rest.Reset();
			Hud?.ShowFalling();
		}

		private void OnPlayerRespawned(object sender, PlayerRespawnArgs e)
		{
			// Also reached when something else respawns the board during a replay.
			EndReplay();
			State = ReplayState.Riding;
			if (_recording != null)
			{
				_recording.Buffer.Clear();
				_recording.Buffer.Limit = _preCrashFrames;
				_recording.Recording = true;
			}

			Hud?.HideAll();
		}
	}
}
