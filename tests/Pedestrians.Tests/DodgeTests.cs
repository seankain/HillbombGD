using System;
using System.Numerics;
using Xunit;

namespace HillBomb3d.Pedestrians.Tests
{
	public class DodgeTests
	{
		private const float Room = 10.0f;

		[Fact]
		public void Approach_KnowsRightFromLeft()
		{
			// Down the street, toward +z. Whoever looks along +z has -x on the right.
			var down = new Vector2(0.0f, 10.0f);
			Assert.Equal(3.0f, Approach.Of(Vector2.Zero, down, new Vector2(-3.0f, 20.0f)).Offset, 4);
			Assert.Equal(-3.0f, Approach.Of(Vector2.Zero, down, new Vector2(3.0f, 20.0f)).Offset, 4);
			Assert.Equal(-1.0f, Approach.Of(Vector2.Zero, down, Vector2.Zero).Right.X, 4);
		}

		[Fact]
		public void Approach_IsTheTimeUntilTheRiderIsLevel()
		{
			Assert.Equal(2.0f, Approach.Of(Vector2.Zero, new Vector2(0.0f, 10.0f), new Vector2(1.0f, 20.0f)).Time, 4);
			Assert.Equal(-1.0f, Approach.Of(Vector2.Zero, new Vector2(0.0f, 10.0f), new Vector2(1.0f, -10.0f)).Time, 4);
		}

		[Theory]
		[InlineData(10.0f, 0.5f, 10.0f, true)]
		[InlineData(10.0f, 3.0f, 10.0f, false)] // passes at a distance
		[InlineData(10.0f, 0.5f, 30.0f, false)] // far away
		[InlineData(10.0f, 0.5f, -2.0f, false)] // has passed
		[InlineData(1.0f, 0.5f, 1.0f, false)] // rolls slowly
		[InlineData(0.0f, 0.5f, 1.0f, false)] // stands
		public void OnlyAFastRiderOnTheWayIsADanger(float speed, float aside, float ahead, bool expected)
		{
			Approach approach = Approach.Of(Vector2.Zero, new Vector2(0.0f, speed), new Vector2(aside, ahead));
			Assert.Equal(expected, approach.PassesWithin(Approach.DangerDistance, 1.5f));
		}

		[Theory]
		[InlineData(0.8f)]
		[InlineData(-0.8f)]
		public void DashesToTheNearerSide(float offset)
		{
			float dash = Dodge.Choose(ApproachAt(offset, 1.5f), Room, Room);
			Assert.Equal(offset > 0.0f ? Dodge.SafeDistance - offset : -Dodge.SafeDistance - offset, dash, 4);
		}

		[Theory]
		[InlineData(0.5f)]
		[InlineData(-0.5f)]
		public void CrossesTheCourse_WhenTheNearerSideIsBlockedAndThereIsTime(float offset)
		{
			float roomRight = offset > 0.0f ? 0.3f : Room;
			float roomLeft = offset > 0.0f ? Room : 0.3f;
			float dash = Dodge.Choose(ApproachAt(offset, 1.5f), roomRight, roomLeft);
			Assert.True(dash * offset < 0.0f, $"dashes {dash} m");
		}

		[Theory]
		[InlineData(0.5f)]
		[InlineData(-0.5f)]
		public void DoesNotCrossTheCourse_WhenTheRiderIsTooClose(float offset)
		{
			float roomRight = offset > 0.0f ? 0.3f : Room;
			float roomLeft = offset > 0.0f ? Room : 0.3f;
			float dash = Dodge.Choose(ApproachAt(offset, 0.4f), roomRight, roomLeft);
			Assert.True(dash * offset > 0.0f, $"dashes {dash} m");
		}

		[Fact]
		public void NeverDashesFartherThanThereIsRoom()
		{
			for (float offset = -2.0f; offset <= 2.0f; offset += 0.1f)
			{
				for (float room = 0.0f; room < 3.0f; room += 0.25f)
				{
					float dash = Dodge.Choose(ApproachAt(offset, 1.0f), room, 3.0f - room);
					Assert.InRange(dash, room - 3.0f, room);
				}
			}
		}

		[Fact]
		public void Reach_IsWhereTheDashGetsTo()
		{
			const float Step = 0.001f;
			float speed = 0.0f;
			float distance = 0.0f;
			for (int i = 1; i <= 2000; i++)
			{
				speed = MathF.Min(speed + (Dodge.Acceleration * Step), Dodge.Speed);
				distance += speed * Step;
				Assert.Equal(distance, Dodge.Reach(i * Step), 0.01f);
			}
		}

		private static Approach ApproachAt(float offset, float time)
		{
			// To the right of a rider who goes toward +z is -x.
			return Approach.Of(Vector2.Zero, new Vector2(0.0f, 10.0f), new Vector2(-offset, 10.0f * time));
		}
	}
}
