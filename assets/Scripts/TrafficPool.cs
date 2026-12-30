using System.Collections.Generic;
using Godot;

public partial class TrafficPool : Node3D
{
	/// <summary>
	/// The vehicles of the traffic: scenes with an <see cref="NpcCar"/> at the root. The pool holds as
	/// many of one as of another, so each is equally frequent; one that is listed twice is twice as
	/// frequent.
	/// </summary>
	[Export]
	public PackedScene[] NpcCarScenes = [];

	/// <summary>
	/// Colours of the vehicles, each equally likely. A vehicle keeps its colour while the pool exists:
	/// a crash replay records where it was, but not what colour it had.
	/// </summary>
	[Export]
	public ColorPalette Paints = new() { Colors = [Colors.White] };

	[Export]
	public int PoolSize = 20;

	private List<NpcCar> _available;
	private HashSet<NpcCar> _active;
	private TrafficSimulator _simulator;
	private RandomNumberGenerator _rng;

	/// <summary>Knows the cars on the street; null until <see cref="SetSimulator"/>.</summary>
	public TrafficSimulator Simulator => _simulator;

	public override void _Ready()
	{
		_available = new List<NpcCar>(PoolSize);
		_active = new HashSet<NpcCar>();
		_rng = new RandomNumberGenerator();
		_rng.Randomize();
		if (NpcCarScenes.Length == 0)
		{
			GD.PushError($"{GetPath()}: {nameof(NpcCarScenes)} is empty, so there is no traffic.");
			return;
		}

		Color[] paints = Paints.Colors;
		for (int i = 0; i < PoolSize; i++)
		{
			var carNode = NpcCarScenes[i % NpcCarScenes.Length].Instantiate<NpcCar>();
			AddChild(carNode);
			carNode.AddToGroup("MovableObstacles");
			carNode.Paint(paints[_rng.RandiRange(0, paints.Length - 1)]);
			carNode.CarReachedSink += HandleCarReachedSink;
			carNode.Disable();
			_available.Add(carNode);
		}
	}

	public void SetSimulator(TrafficSimulator simulator)
	{
		_simulator = simulator;
	}

	/// <summary>
	/// Takes a car out of the pool, any of those that are left, still disabled;
	/// <see cref="NpcCar.TryActivate"/> places and enables it.
	/// </summary>
	public NpcCar Checkout()
	{
		if (_available.Count == 0)
		{
			return null;
		}

		int index = _rng.RandiRange(0, _available.Count - 1);
		NpcCar car = _available[index];
		_available.RemoveAt(index);
		_active.Add(car);
		if (_simulator != null)
		{
			car.SetSimulator(_simulator);
		}

		return car;
	}

	public void Return(NpcCar car)
	{
		if (!_active.Contains(car))
		{
			return;
		}

		car.Reset();
		car.Disable();
		_active.Remove(car);
		_available.Add(car);
	}

	public void ReturnAll()
	{
		var carsToReturn = new List<NpcCar>(_active);
		foreach (var car in carsToReturn)
		{
			Return(car);
		}
	}

	/// <summary>
	/// Returns the cars on a chunk that has moved. The other cars plan their routes anew, as these may
	/// lead over that chunk.
	/// </summary>
	public void ReturnCarsOn(HillChunk chunk)
	{
		foreach (NpcCar car in new List<NpcCar>(_active))
		{
			if (car.IsOn(chunk))
			{
				Return(car);
			}
			else
			{
				car.ForgetRoute();
			}
		}
	}

	private void HandleCarReachedSink(NpcCar car)
	{
		Return(car);
	}
}
