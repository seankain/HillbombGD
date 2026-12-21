using System;

namespace HillBomb3d.Replay
{
	/// <summary>
	/// Recorded frames, one per physics tick, each a fixed number of floats. The frames live in a
	/// ring allocated once; appending at <see cref="Limit"/> drops the oldest frame, so the buffer
	/// holds the last <see cref="Limit"/> ticks. Engine-free.
	/// </summary>
	public sealed class ReplayBuffer
	{
		private readonly float[] _data;
		private int _start; // ring index of the oldest frame
		private int _count;
		private int _limit;

		public ReplayBuffer(int stride, int capacity)
		{
			if (stride < 1)
			{
				throw new ArgumentOutOfRangeException(nameof(stride), "A frame holds at least one float.");
			}

			if (capacity < 1)
			{
				throw new ArgumentOutOfRangeException(nameof(capacity), "The buffer holds at least one frame.");
			}

			Stride = stride;
			Capacity = capacity;
			_limit = capacity;
			_data = new float[(long)stride * capacity];
		}

		/// <summary>Floats per frame.</summary>
		public int Stride { get; }

		/// <summary>Most frames the buffer can hold.</summary>
		public int Capacity { get; }

		/// <summary>Frames held.</summary>
		public int Count => _count;

		/// <summary>
		/// Most frames kept, 1 to <see cref="Capacity"/>. Lowering it below <see cref="Count"/> drops the
		/// oldest frames at once.
		/// </summary>
		public int Limit
		{
			get => _limit;
			set
			{
				_limit = Math.Clamp(value, 1, Capacity);
				while (_count > _limit)
				{
					DropOldest();
				}
			}
		}

		/// <summary>Tick of the oldest frame. Ticks count physics steps since <see cref="Clear"/>.</summary>
		public long FirstTick { get; private set; }

		/// <summary>Tick of the newest frame; <see cref="FirstTick"/> − 1 when empty.</summary>
		public long LastTick => FirstTick + _count - 1;

		/// <summary>Seconds from the oldest to the newest frame at <paramref name="tickSeconds"/> per tick.</summary>
		public double Duration(double tickSeconds)
		{
			return Math.Max(_count - 1, 0) * tickSeconds;
		}

		/// <summary>
		/// Adds the frame of the next tick and returns it for writing; its previous contents are
		/// undefined. Drops the oldest frame when the buffer is at <see cref="Limit"/>.
		/// </summary>
		public Span<float> Append()
		{
			if (_count >= _limit)
			{
				DropOldest();
			}

			int ring = (_start + _count) % Capacity;
			_count++;
			return new Span<float>(_data, ring * Stride, Stride);
		}

		/// <summary>The newest frame. The buffer must not be empty.</summary>
		public Span<float> Last()
		{
			return FrameAt(_count - 1);
		}

		/// <summary>Frame at an index from the oldest (0) to the newest (<see cref="Count"/> − 1).</summary>
		public Span<float> FrameAt(int index)
		{
			if (index < 0 || index >= _count)
			{
				throw new ArgumentOutOfRangeException(nameof(index));
			}

			int ring = (_start + index) % Capacity;
			return new Span<float>(_data, ring * Stride, Stride);
		}

		/// <summary>Frame of a tick, clamped to the recorded range. The buffer must not be empty.</summary>
		public Span<float> Frame(long tick)
		{
			long index = Math.Clamp(tick - FirstTick, 0, _count - 1);
			return FrameAt((int)index);
		}

		/// <summary>Removes every frame; the next appended frame is tick 0.</summary>
		public void Clear()
		{
			_start = 0;
			_count = 0;
			FirstTick = 0;
		}

		private void DropOldest()
		{
			_start = (_start + 1) % Capacity;
			_count--;
			FirstTick++;
		}
	}
}
