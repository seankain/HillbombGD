namespace HillBomb3d.Buildings.Generation
{
	/// <summary>
	/// Piece dimensions in metres, measured from the GLB accessors
	/// (<c>tools/house-grammar-prototype/inspect_assets.py bounds</c>; table in
	/// <c>docs/procedural-houses-design.md</c>, "Module dimensions").
	/// </summary>
	public static class HouseModules
	{
		/// <summary>Storey height: single_bay height, garage height, door top above the threshold.</summary>
		public const double Storey = 3.5;

		/// <summary>single_bay width at the wall line.</summary>
		public const double BayWidth = 4.0;

		/// <summary>single_bay front face width.</summary>
		public const double BayFront = 2.0;

		/// <summary>single_bay projection in front of the facade plane.</summary>
		public const double BayDepth = 1.0;

		/// <summary>window_1 frame width.</summary>
		public const double WindowWidth = 1.1;

		/// <summary>Window sill above the storey floor.</summary>
		public const double WindowSill = 0.8;

		/// <summary>door1 width.</summary>
		public const double DoorWidth = 2.0;

		/// <summary>door1 plinth depth below the landing (threshold).</summary>
		public const double DoorBelow = 0.626;

		/// <summary>door1 top above the threshold.</summary>
		public const double DoorHeight = 3.5;

		/// <summary>door1 stoop projection in front of the facade plane.</summary>
		public const double DoorProjection = 1.546;

		/// <summary>Garage-col box width.</summary>
		public const double GarageWidth = 4.0;

		/// <summary>Garage-col box height.</summary>
		public const double GarageHeight = 3.5;

		/// <summary>dentil_molding and dentil_molding_small segment length.</summary>
		public const double DentilLength = 2.0;

		/// <summary>fireescape width.</summary>
		public const double FireEscapeWidth = 2.9;

		/// <summary>fireescape platform height above the piece origin.</summary>
		public const double FireEscapePlatform = 3.8;
	}
}
