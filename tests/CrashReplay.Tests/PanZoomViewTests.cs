using System;
using System.Numerics;
using Xunit;

namespace HillBomb3d.Replay.Tests
{
	public class PanZoomViewTests
	{
		private const float Deg = MathF.PI / 180f;

		private static void AssertNear(Vector3 expected, Vector3 actual, float tolerance = 1e-5f)
		{
			Assert.True(Vector3.Distance(expected, actual) <= tolerance, $"expected {expected}, got {actual}");
		}

		private static void AssertNear(float expected, float actual, float tolerance = 1e-5f)
		{
			Assert.True(MathF.Abs(expected - actual) <= tolerance, $"expected {expected}, got {actual}");
		}

		private static float Zoom(float fov)
		{
			return MathF.Log(MathF.Tan(fov * MathF.PI / 360f));
		}

		[Fact]
		public void FramingFov_FillsTheFramingAtTheDistance()
		{
			float fov = PanZoomView.FramingFov(10f, 1.8f, 0.35f);
			float viewHeight = 2f * 10f * MathF.Tan(fov * MathF.PI / 360f);
			AssertNear(0.35f, 1.8f / viewHeight);
		}

		[Fact]
		public void Start_LooksAlongTheGivenDirection()
		{
			var view = new PanZoomView();
			var look = new Vector3(1f, 0.5f, -2f);
			view.Start(new Vector3(1f, 2f, 3f), look, 60f);
			AssertNear(Vector3.Normalize(look), view.Forward);
			AssertNear(60f, view.Fov, 1e-4f);
			AssertNear(new Vector3(1f, 2f, 3f), view.Position);
			Assert.True(view.Panning);
		}

		[Fact]
		public void Update_BeginsThePanFromTheStartView()
		{
			var view = new PanZoomView();
			view.Start(Vector3.Zero, -Vector3.UnitZ, 60f);
			view.Update(new Vector3(10f, 0f, 0f), 0.0);
			AssertNear(-Vector3.UnitZ, view.Forward);
			AssertNear(60f, view.Fov, 1e-4f);
		}

		[Fact]
		public void Update_EndsThePanOnTheSubjectAfterPanSeconds()
		{
			var view = new PanZoomView { PanSeconds = 1f, TrackRate = 0f, ZoomRate = 0f };
			view.Start(Vector3.Zero, -Vector3.UnitZ, 60f);
			var subject = new Vector3(10f, 2f, 5f);
			for (int i = 0; i < 3; i++)
			{
				view.Update(subject, 0.25);
				Assert.True(view.Panning);
			}

			view.Update(subject, 0.25);
			Assert.False(view.Panning);
			AssertNear(Vector3.Normalize(subject), view.Forward, 1e-4f);
			float expected = Math.Clamp(PanZoomView.FramingFov(subject.Length(), 1.8f, 0.35f), 12f, 70f);
			AssertNear(expected, view.Fov, 1e-3f);
		}

		[Fact]
		public void Pan_EasesInAndOut()
		{
			var view = new PanZoomView { PanSeconds = 1f, TrackRate = 0f, ZoomRate = 0f };
			view.Start(Vector3.Zero, -Vector3.UnitZ, 60f);
			var subject = new Vector3(-10f, 0f, 0f); // 90 degrees to the left
			view.Update(subject, 0.25);
			AssertNear(0.15625f * 90f * Deg, view.Yaw);
			view.Update(subject, 0.25);
			AssertNear(0.5f * 90f * Deg, view.Yaw);
			view.Update(subject, 0.25);
			AssertNear(0.84375f * 90f * Deg, view.Yaw);
		}

		[Fact]
		public void Pan_TurnsTheShorterWay()
		{
			var view = new PanZoomView { PanSeconds = 1f, TrackRate = 0f, ZoomRate = 0f };
			view.Start(Vector3.Zero, PanZoomView.Direction(170f * Deg, 0f), 60f);
			view.Update(PanZoomView.Direction(-170f * Deg, 0f) * 10f, 0.5);

			// Halfway from 170 to 190 degrees is 180 degrees, along +Z; the long way round passes 0, along −Z.
			AssertNear(Vector3.UnitZ, view.Forward, 1e-4f);
		}

		[Fact]
		public void Pan_KeepsItsDirectionWhenTheSubjectCrossesBehind()
		{
			var view = new PanZoomView { PanSeconds = 1f, TrackRate = 0f, ZoomRate = 0f };
			view.Start(Vector3.Zero, -Vector3.UnitZ, 60f);
			float previous = view.Yaw;
			for (int i = 0; i <= 10; i++)
			{
				// From 175 to 185 degrees, across the turn of half a circle from the start view.
				view.Update(PanZoomView.Direction((175f + i) * Deg, 0f) * 10f, 0.1);
				Assert.True(view.Yaw >= previous, $"step {i}: yaw {view.Yaw} after {previous}");
				previous = view.Yaw;
			}

			Assert.False(view.Panning);
			AssertNear(PanZoomView.Direction(185f * Deg, 0f), view.Forward, 1e-4f);
		}

		[Fact]
		public void Zoom_NarrowsWithDistance()
		{
			var view = new PanZoomView { PanSeconds = 0f, TrackRate = 0f, ZoomRate = 0f, MinFov = 1f, MaxFov = 120f };
			view.Start(Vector3.Zero, -Vector3.UnitZ, 60f);
			view.Update(new Vector3(0f, 0f, -5f), 0.0);
			float near = view.Fov;
			view.Update(new Vector3(0f, 0f, -20f), 0.1);
			float far = view.Fov;
			AssertNear(PanZoomView.FramingFov(5f, 1.8f, 0.35f), near, 1e-3f);
			AssertNear(PanZoomView.FramingFov(20f, 1.8f, 0.35f), far, 1e-3f);
			Assert.True(far < near);
		}

		[Fact]
		public void Zoom_StaysWithinTheLimits()
		{
			var view = new PanZoomView { PanSeconds = 0f, ZoomRate = 0f, MinFov = 12f, MaxFov = 70f };
			view.Start(Vector3.Zero, -Vector3.UnitZ, 60f);
			view.Update(new Vector3(0f, 0f, -500f), 0.0);
			AssertNear(12f, view.Fov, 1e-3f);
			view.Update(new Vector3(0f, 0f, -0.5f), 0.1);
			AssertNear(70f, view.Fov, 1e-3f);
		}

		[Fact]
		public void Zoom_EasesAtTheRate()
		{
			var view = new PanZoomView { PanSeconds = 0f, TrackRate = 0f, ZoomRate = 5f, MinFov = 1f, MaxFov = 120f };
			view.Start(Vector3.Zero, -Vector3.UnitZ, 60f);
			view.Update(new Vector3(0f, 0f, -5f), 0.0);
			view.Update(new Vector3(0f, 0f, -20f), 0.2);
			float from = Zoom(PanZoomView.FramingFov(5f, 1.8f, 0.35f));
			float to = Zoom(PanZoomView.FramingFov(20f, 1.8f, 0.35f));
			AssertNear(from + ((to - from) * (1f - MathF.Exp(-1f))), Zoom(view.Fov));
		}

		[Fact]
		public void Update_StaysWhereItStands()
		{
			var view = new PanZoomView();
			var position = new Vector3(2f, 3f, 4f);
			view.Start(position, -Vector3.UnitZ, 60f);
			for (int i = 0; i < 120; i++)
			{
				view.Update(new Vector3(i * 0.2f, 0f, -10f), 1.0 / 60.0);
			}

			AssertNear(position, view.Position);
		}

		[Fact]
		public void Track_EasesTowardTheSubjectAtTheRate()
		{
			var view = new PanZoomView { PanSeconds = 0f, TrackRate = 10f, ZoomRate = 0f };
			view.Start(Vector3.Zero, -Vector3.UnitZ, 60f);
			view.Update(new Vector3(0f, 0f, -10f), 0.0);
			view.Update(PanZoomView.Direction(0.5f, 0f) * 10f, 0.1);
			AssertNear(0.5f * (1f - MathF.Exp(-1f)), view.Yaw);
		}

		[Fact]
		public void Update_DoesNotDependOnTheStepSize()
		{
			var once = new PanZoomView { PanSeconds = 1f, TrackRate = 6f, ZoomRate = 4f };
			var twice = new PanZoomView { PanSeconds = 1f, TrackRate = 6f, ZoomRate = 4f };
			once.Start(Vector3.Zero, -Vector3.UnitZ, 60f);
			twice.Start(Vector3.Zero, -Vector3.UnitZ, 60f);
			var first = new Vector3(5f, 1f, -5f);
			once.Update(first, 0.0);
			twice.Update(first, 0.0);
			var subject = new Vector3(-3f, 2f, -8f);
			once.Update(subject, 0.5);
			twice.Update(subject, 0.25);
			twice.Update(subject, 0.25);
			AssertNear(once.Yaw, twice.Yaw);
			AssertNear(once.Pitch, twice.Pitch);
			AssertNear(once.Fov, twice.Fov, 1e-3f);
		}

		[Fact]
		public void PanOver_StartsFromTheViewNow()
		{
			var view = new PanZoomView { PanSeconds = 1f, TrackRate = 0f, ZoomRate = 0f };
			view.Start(Vector3.Zero, -Vector3.UnitZ, 60f);
			view.Update(new Vector3(-10f, 0f, 0f), 1.0);
			Assert.False(view.Panning);
			Vector3 forward = view.Forward;
			float fov = view.Fov;

			view.PanOver();
			Assert.True(view.Panning);
			var next = new Vector3(0f, 3f, 10f);
			view.Update(next, 0.0);
			AssertNear(forward, view.Forward);
			AssertNear(fov, view.Fov, 1e-3f);
			view.Update(next, 1.0);
			AssertNear(Vector3.Normalize(next), view.Forward, 1e-4f);
		}

		[Fact]
		public void Update_KeepsTheYawForASubjectStraightAbove()
		{
			var view = new PanZoomView { PanSeconds = 0f, TrackRate = 0f, MaxPitch = 1.4f };
			view.Start(Vector3.Zero, PanZoomView.Direction(0.7f, 0f), 60f);
			view.Update(new Vector3(0f, 5f, 0f), 0.1);
			AssertNear(0.7f, view.Yaw);
			AssertNear(1.4f, view.Pitch);
		}

		[Fact]
		public void EaseFov_MovesEvenlyInZoom()
		{
			float eased = PanZoomView.EaseFov(10f, 40f, 2f, 0.5);
			AssertNear(Zoom(10f) + ((Zoom(40f) - Zoom(10f)) * (1f - MathF.Exp(-1f))), Zoom(eased));
			AssertNear(40f, PanZoomView.EaseFov(10f, 40f, 0f, 0.1), 1e-3f);
		}
	}
}
