using System;
using System.Numerics;
using Xunit;

namespace HillBomb3d.Replay.Tests
{
	public class FollowViewTests
	{
		private const float Tolerance = 1e-5f;

		private static void AssertNear(Vector3 expected, Vector3 actual, float tolerance = Tolerance)
		{
			Assert.True(Vector3.Distance(expected, actual) <= tolerance, $"expected {expected}, got {actual}");
		}

		[Fact]
		public void Update_PutsTheFocusOnTheFirstPoint()
		{
			var view = new FollowView();
			view.Start(Vector3.UnitZ, Vector3.Zero);
			view.Update(new Vector3(3f, 1f, -2f), 1.0 / 60.0);
			AssertNear(new Vector3(3f, 1f, -2f), view.Focus);
		}

		[Fact]
		public void Update_EasesTowardThePointAtTheRate()
		{
			var view = new FollowView { Rate = 10f };
			view.Start(Vector3.UnitZ, Vector3.Zero);
			view.Update(Vector3.Zero, 0.1);
			view.Update(new Vector3(0f, 0f, 2f), 0.1);
			float expected = 2f * (1f - MathF.Exp(-1f));
			AssertNear(new Vector3(0f, 0f, expected), view.Focus);
		}

		[Fact]
		public void Update_DoesNotDependOnTheStepSize()
		{
			var once = new FollowView { Rate = 6f };
			var twice = new FollowView { Rate = 6f };
			once.Start(Vector3.UnitZ, Vector3.Zero);
			twice.Start(Vector3.UnitZ, Vector3.Zero);
			once.Update(Vector3.Zero, 0.0);
			twice.Update(Vector3.Zero, 0.0);
			var target = new Vector3(1f, -2f, 3f);
			once.Update(target, 0.2);
			twice.Update(target, 0.1);
			twice.Update(target, 0.1);
			AssertNear(once.Focus, twice.Focus);
		}

		[Fact]
		public void Update_CutsToAPointFartherThanTheCutDistance()
		{
			var view = new FollowView { Rate = 10f, CutDistance = 10f };
			view.Start(Vector3.UnitZ, Vector3.Zero);
			view.Update(Vector3.Zero, 0.0);
			view.Update(new Vector3(0f, 0f, 9f), 1.0 / 60.0);
			Assert.True(view.Focus.Z < 9f);
			view.Update(new Vector3(0f, 0f, 40f), 1.0 / 60.0);
			AssertNear(new Vector3(0f, 0f, 40f), view.Focus);
		}

		[Fact]
		public void Cut_PutsTheFocusOnTheNextPoint()
		{
			var view = new FollowView { Rate = 10f };
			view.Start(Vector3.UnitZ, Vector3.Zero);
			view.Update(Vector3.Zero, 0.0);
			view.Cut();
			view.Update(new Vector3(2f, 0f, 0f), 1.0 / 60.0);
			AssertNear(new Vector3(2f, 0f, 0f), view.Focus);
		}

		[Fact]
		public void ZeroRate_KeepsTheFocusOnThePoint()
		{
			var view = new FollowView { Rate = 0f };
			view.Start(Vector3.UnitZ, Vector3.Zero);
			view.Update(Vector3.Zero, 0.0);
			view.Update(new Vector3(0.5f, 0f, 0f), 1.0 / 60.0);
			AssertNear(new Vector3(0.5f, 0f, 0f), view.Focus);
		}

		[Fact]
		public void Position_IsBehindAlongTheHeadingAndAbove()
		{
			var view = new FollowView { Distance = 4f, Height = 2f };
			view.Start(new Vector3(3f, 0f, 4f), Vector3.Zero);
			view.Update(new Vector3(10f, 1f, 10f), 0.0);
			AssertNear(new Vector3(10f - 2.4f, 3f, 10f - 3.2f), view.Position);
		}

		[Fact]
		public void Start_UsesTheHorizontalPartOfTheHeading()
		{
			var view = new FollowView();
			view.Start(new Vector3(3f, -7f, 4f), Vector3.UnitX);
			AssertNear(new Vector3(0.6f, 0f, 0.8f), view.Heading);
		}

		[Fact]
		public void Start_FallsBackWhenTheHeadingIsVertical()
		{
			var view = new FollowView();
			view.Start(new Vector3(0f, -9f, 0f), new Vector3(-2f, -1f, 0f));
			AssertNear(-Vector3.UnitX, view.Heading);
			view.Start(Vector3.Zero, Vector3.UnitY);
			AssertNear(-Vector3.UnitZ, view.Heading);
		}

		[Fact]
		public void Start_PutsTheFocusOnTheNextPoint()
		{
			var view = new FollowView { Rate = 10f };
			view.Start(Vector3.UnitZ, Vector3.Zero);
			view.Update(Vector3.Zero, 0.0);
			view.Start(Vector3.UnitX, Vector3.Zero);
			view.Update(new Vector3(1f, 1f, 1f), 1.0 / 60.0);
			AssertNear(new Vector3(1f, 1f, 1f), view.Focus);
		}
	}
}
