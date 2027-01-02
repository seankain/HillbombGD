using System;
using System.Collections.Generic;
using System.Linq;
using Godot;
using HillBomb3d.Obstacles;
using HillBomb3d.Rider;

namespace HillBomb3d.Replay
{
	/// <summary>
	/// Crash replay. While the player rides, every physics step of the last
	/// <see cref="PreCrashSeconds"/> is kept: the board, the rider's pose, and the cars, pedestrians and
	/// movable obstacles around. After a crash the recording goes on while the rider falls as a ragdoll,
	/// until the ragdoll comes to rest or <see cref="MaxFallSeconds"/> pass. Then the game pauses, the
	/// view fades to black, and the recording plays in a loop, fading in, seen through
	/// <see cref="SpectatorCamera"/>, until the player resets (the Reset action), which also ends a fall
	/// or a fade early. Until the player looks or moves, the camera stands where the view was at the
	/// crash, <see cref="CrashViewAside"/> aside, and pans and zooms to keep the rider's hips framed; at
	/// the start of every loop it pans over to the rider from where it looks.
	/// </summary>
	/// <remarks>
	/// The fade and the replay run while the game is paused. Before them the node pauses with the game, so
	/// the ride and the fall wait when the player pauses it (see <see cref="PauseController"/>).
	/// Recording runs after the board and the ragdoll have moved in a physics step. Bone poses that
	/// skeleton modifiers produce (the rider's leg IK, a pedestrian's physical bones) only exist during
	/// the skeleton update that follows the step, so the channels amend the newest frame then.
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

			/// <summary>The fall has ended: the game is paused and the view fades to black.</summary>
			FadingOut,

			/// <summary>The game is paused and the recording loops.</summary>
			Replaying,
		}

		/// <summary>Room kept between the replay camera and what stands beside it, m.</summary>
		private const float ViewMargin = 0.3f;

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
		/// <summary>Records the movable obstacles, such as recycling bins, in the group "MovableObstacles".</summary>
		[Export] public bool RecordObstacles = true;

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
		/// <summary>Seconds of the fade to black after the fall; 0 cuts to the replay.</summary>
		[Export] public float FadeOutSeconds = 0.5f;
		/// <summary>Seconds of the fade from black as the replay starts; 0 cuts.</summary>
		[Export] public float FadeInSeconds = 0.6f;

		[ExportGroup("Camera")]
		/// <summary>
		/// Metres the replay camera stands aside of where the view was at the crash, across the board's
		/// travel, less if something is in the way. The chase camera is behind the rider on its line, so
		/// in the replay the rider would ride through a camera left there.
		/// </summary>
		[Export] public float CrashViewAside = 2.5f;

		private readonly List<ReplayChannel> _channels = new List<ReplayChannel>();
		private readonly ReplayPlayhead _playhead = new ReplayPlayhead();
		private readonly RestDetector _rest = new RestDetector();
		private readonly ScreenFade _fade = new ScreenFade();
		private ReplayRecording _recording;
		private double _tickSeconds = 1.0 / 60.0;
		private int _preCrashFrames = 1;
		private Camera3D _cameraBeforeReplay;
		private int _hipsBone = -1;
		private Vector3 _crashView;
		private Vector3 _replayView;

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

		/// <summary>Cars, pedestrians and movable obstacles recorded.</summary>
		public int RecordedActorCount { get; private set; }

		/// <summary>Where the view was when the board last crashed.</summary>
		public Vector3 CrashViewPosition => _crashView;

		/// <summary>Where the replay camera stands until the player moves it: <see cref="CrashViewPosition"/>, moved aside.</summary>
		public Vector3 ReplayViewPosition => _replayView;

		/// <summary>The black over the view: 0 clear, 1 black.</summary>
		public float FadeOpacity => _fade.Opacity;

		public override void _Ready()
		{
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

			if ((State == ReplayState.FadingOut || State == ReplayState.Replaying) && IsInsideTree())
			{
				GetTree().Paused = false;
			}

			foreach (ReplayChannel channel in _channels)
			{
				channel.Dispose();
			}

			_channels.Clear();
		}

		public override void _Notification(int what)
		{
			// The player pauses the ride or the fall: there is no reset until the game goes on.
			if (what == NotificationPaused)
			{
				Hud?.Hide();
			}
			else if (what == NotificationUnpaused)
			{
				Hud?.Show();
			}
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
					Capture();
					break;
				case ReplayState.Falling:
					Capture();
					UpdateFall(delta);
					break;
			}
		}

		public override void _Process(double delta)
		{
			if (State == ReplayState.FadingOut)
			{
				_fade.Advance(delta);
				Hud?.SetFade(_fade.Opacity);
				if (!_fade.Fading)
				{
					BeginPlayback();
				}
			}
			else if (State == ReplayState.Replaying)
			{
				_fade.Advance(delta);
				Hud?.SetFade(_fade.Opacity);
				int loops = _playhead.Loops;
				_playhead.Advance(delta, _tickSeconds);
				ShowTick(_playhead.Tick);
				if (_playhead.Loops != loops)
				{
					// The rider is back where the replay starts: a tracking camera pans over to it again.
					SpectatorCamera?.PanOver();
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
			else if (State == ReplayState.Replaying && (@event.IsActionPressed("ReplayPause") || @event.IsActionPressed("Pause")))
			{
				GetViewport().SetInputAsHandled();
				_playhead.Paused = !_playhead.Paused;
			}
		}

		/// <summary>Ends the fall, the fade or the replay and respawns the rider, as the Reset action does.</summary>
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

		/// <summary>
		/// Ends the fall now, as when the ragdoll comes to rest: pauses the game and fades the view to
		/// black, and the replay starts once it is black.
		/// </summary>
		public void StartReplay()
		{
			if (State == ReplayState.FadingOut || State == ReplayState.Replaying || _recording == null || _recording.Buffer.Count == 0)
			{
				return;
			}

			if (State == ReplayState.Riding)
			{
				// No crash: the camera stands where the view is now.
				_crashView = GetViewport().GetCamera3D()?.GlobalPosition ?? Board.GlobalPosition;
				_replayView = _crashView;
			}

			State = ReplayState.FadingOut;
			_recording.Recording = false;
			// The fade, the playback and its controls run while the rest of the game is paused.
			ProcessMode = ProcessModeEnum.Always;
			GetTree().Paused = true;
			_fade.FadeOut(FadeOutSeconds);
			Hud?.SetFade(_fade.Opacity);
			if (!_fade.Fading)
			{
				BeginPlayback();
			}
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

			List<Node3D> actors = GetTree().GetNodesInGroup("MovableObstacles").OfType<Node3D>().ToList();
			if (RecordTraffic)
			{
				var cars = new RigidActorReplayChannel(actors.OfType<NpcCar>());
				RecordedActorCount += cars.ActorCount;
				_channels.Add(cars);
			}

			if (RecordPedestrians)
			{
				var pedestrians = new SkinnedActorReplayChannel(actors.OfType<MobileNpc>());
				RecordedActorCount += pedestrians.ActorCount;
				_channels.Add(pedestrians);
			}

			if (RecordObstacles)
			{
				var obstacles = new RigidActorReplayChannel(actors.OfType<MovableObstacle>());
				RecordedActorCount += obstacles.ActorCount;
				_channels.Add(obstacles);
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

		/// <summary>Plays the recording from its first frame in <see cref="SpectatorCamera"/>, fading in from black.</summary>
		private void BeginPlayback()
		{
			State = ReplayState.Replaying;
			_playhead.HoldSeconds = LoopHoldSeconds;
			_playhead.Start(_recording.Buffer.FirstTick, _recording.Buffer.LastTick);

			// The rider as the fall left it, the last thing in view, before the first frame moves it back.
			Vector3? rest = RiderFocus();
			foreach (ReplayChannel channel in _channels)
			{
				channel.BeginPlayback();
			}

			_cameraBeforeReplay = GetViewport().GetCamera3D();
			if (SpectatorCamera != null)
			{
				SpectatorCamera.Begin(_cameraBeforeReplay);
				Vector3 look = rest.HasValue ? rest.Value - _replayView : -SpectatorCamera.GlobalBasis.Z;
				Func<Vector3?> rider = _hipsBone >= 0 ? RiderFocus : null;
				SpectatorCamera.Track(_replayView, look, rider);
			}

			ShowTick(_playhead.Tick);
			_fade.FadeIn(FadeInSeconds);
			Hud?.SetFade(_fade.Opacity);
			Hud?.ShowReplay(0.0, _playhead.Length(_tickSeconds), false);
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

		/// <summary>Leaves the fade or the replay with the scene as it was when the fall ended, and unpauses.</summary>
		private void EndReplay()
		{
			if (State != ReplayState.FadingOut && State != ReplayState.Replaying)
			{
				return;
			}

			if (State == ReplayState.Replaying)
			{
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
			}

			_cameraBeforeReplay = null;
			_fade.Clear();
			Hud?.SetFade(0f);
			GetTree().Paused = false;
			ProcessMode = ProcessModeEnum.Inherit;
			State = ReplayState.Riding;
		}

		/// <summary>
		/// Keeps where the view is at the crash, and the place the replay camera will stand:
		/// <see cref="CrashViewAside"/> across <paramref name="travel"/>, on the side the view is already
		/// on unless the other side has more room. Called in the physics step of the crash, when the
		/// space can be queried.
		/// </summary>
		private void PlaceReplayView(Vector3 travel)
		{
			Camera3D camera = GetViewport().GetCamera3D();
			_crashView = camera != null ? camera.GlobalPosition : Board.GlobalPosition + (Vector3.Up * 2f);
			_replayView = _crashView;

			var flat = new Vector3(travel.X, 0f, travel.Z);
			if (flat.LengthSquared() < 1e-6f && camera != null)
			{
				Vector3 forward = -camera.GlobalBasis.Z;
				flat = new Vector3(forward.X, 0f, forward.Z);
			}

			if (flat.LengthSquared() < 1e-6f || CrashViewAside <= 0f)
			{
				return;
			}

			Vector3 across = flat.Normalized().Cross(Vector3.Up);
			if ((_crashView - Board.GlobalPosition).Dot(across) < 0f)
			{
				across = -across;
			}

			float room = Room(_crashView, across);
			if (room < CrashViewAside + ViewMargin)
			{
				float otherRoom = Room(_crashView, -across);
				if (otherRoom > room)
				{
					across = -across;
					room = otherRoom;
				}
			}

			_replayView = _crashView + (across * Mathf.Clamp(room - ViewMargin, 0f, CrashViewAside));
		}

		/// <summary>Free distance from <paramref name="from"/> along the unit <paramref name="direction"/>, up to the aside distance and the margin, m.</summary>
		private float Room(Vector3 from, Vector3 direction)
		{
			float reach = CrashViewAside + ViewMargin;
			var exclude = new Godot.Collections.Array<Rid> { Board.GetRid() };
			if (Ragdoll != null)
			{
				foreach (RigidBody3D body in Ragdoll.Bodies)
				{
					exclude.Add(body.GetRid());
				}
			}

			PhysicsRayQueryParameters3D query = PhysicsRayQueryParameters3D.Create(from, from + (direction * reach), uint.MaxValue, exclude);
			Godot.Collections.Dictionary hit = Board.GetWorld3D().DirectSpaceState.IntersectRay(query);
			return hit.Count > 0 ? from.DistanceTo(hit["position"].AsVector3()) : reach;
		}

		private void OnBoardCrashed(object sender, BoardCrashedEventArgs e)
		{
			if (_recording == null)
			{
				Initialize();
			}

			State = ReplayState.Falling;
			PlaceReplayView(e.VelocityBefore);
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
