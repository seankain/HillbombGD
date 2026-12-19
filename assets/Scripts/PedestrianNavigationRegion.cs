using System.Collections.Generic;
using Godot;

/// <summary>
/// Navigation region whose navigation mesh is rebaked at runtime, so that
/// props placed or randomized per chunk (trees, poles, debris, houses) are cut
/// out of the area pedestrians walk on.
///
/// Walkable area: the MeshInstance3D nodes below the region, visible or not.
/// In HillChunk these are hidden plane meshes that outline the sidewalk and
/// crosswalk corridor, so pedestrians never leave that corridor, whatever
/// else the chunk contains. The navigation mesh supplies the agent and cell
/// settings; its source geometry settings are not used.
///
/// Obstacles: every node in <see cref="ObstacleGroup"/> below
/// <see cref="ObstacleSearchRoot"/>. The collision shapes of such a node and of
/// its descendants are sliced at pedestrian height above the corridor,
/// projected onto the ground plane and removed from the walkable area with the
/// navigation mesh's agent radius as clearance.
///
/// Call <see cref="Rebake"/> after moving, adding or removing obstacles.
/// Moving the whole chunk needs no rebake: the navigation mesh is stored
/// relative to the region.
/// </summary>
public partial class PedestrianNavigationRegion : NavigationRegion3D
{
	/// <summary>Group that marks props pedestrians must walk around.</summary>
	[Export]
	public string ObstacleGroup = "PedestrianObstacles";

	/// <summary>
	/// Only obstacles below this node are used. When unset, the nearest
	/// <see cref="HillChunk"/> ancestor is used, or the region's parent when
	/// there is none, so obstacles of other chunks are never included.
	/// </summary>
	[Export]
	public Node ObstacleSearchRoot;

	/// <summary>Bakes once the scene is ready, replacing the stored mesh.</summary>
	[Export]
	public bool BakeOnReady = true;

	/// <summary>
	/// Distance added around each obstacle footprint before the agent radius
	/// is applied. It must be at least half a navigation mesh cell, or thin
	/// obstacles such as walls can fall between cell centers and be missed.
	/// </summary>
	[Export]
	public float ObstaclePadding = 0.25f;

	/// <summary>
	/// Depth below the corridor surface down to which obstacle geometry still
	/// blocks the corridor. The corridor meshes may float above the ground
	/// collision, so obstacle geometry slightly below them is still in the way.
	/// Geometry higher than the agent height above the corridor surface, such
	/// as tree canopies and signs, never blocks it.
	/// </summary>
	[Export]
	public float ObstacleDepthBelowCorridor = 1.5f;

	/// <summary>
	/// False from a <see cref="Rebake"/> request until the region's navigation
	/// data reflects the result, so that random points and region queries use
	/// it. The navigation map merges the data at its next update, and agents
	/// re-plan their paths when the map changes.
	/// </summary>
	public bool IsNavigationReady => !_bakeQueued && !_bakeInProgress && !_awaitingRegionUpdate;

	/// <summary>Number of obstacle footprints cut out by the last bake.</summary>
	public int LastObstructionCount { get; private set; }

	// Points per circle when a round collision shape is approximated by a
	// polygon.
	private const int CircleSegments = 12;

	// Points of the regular polygon added around each footprint point to pad
	// it. The polygon circumscribes a circle with the padding as radius.
	private const int PaddingSegments = 8;

	private const float Epsilon = 1e-5f;

	private bool _bakeInProgress;
	private bool _bakeQueued;
	private bool _awaitingRegionUpdate;
	private long _bakedRegionIteration;
	private int _obstructionsInBake;

	public override void _Ready()
	{
		// The navigation mesh resource is shared by every instance of the
		// chunk scene. Each region bakes its own copy so a rebake in one chunk
		// leaves the others untouched.
		NavigationMesh = (NavigationMesh)(NavigationMesh?.Duplicate() ?? new NavigationMesh());

		// Build the region's navigation data on the main thread, during the
		// navigation server's update. Asynchronous builds could finish with
		// the previous mesh after a bake, which the iteration check in
		// _PhysicsProcess would mistake for the new one. The corridor mesh is
		// small, so the build takes negligible time.
		NavigationServer3D.RegionSetUseAsyncIterations(GetRid(), false);

		// Physics processing only waits for a baked mesh to reach the region.
		SetPhysicsProcess(false);

		if (BakeOnReady)
		{
			Rebake();
		}
	}

	public override void _EnterTree()
	{
		// A bake requested while the region was outside the tree was skipped.
		if (_bakeQueued && !_bakeInProgress)
		{
			CallDeferred(MethodName.StartBake);
		}
	}

	public override void _PhysicsProcess(double delta)
	{
		if (!_awaitingRegionUpdate)
		{
			return;
		}

		// The region's next build after the bake uses the new mesh.
		if (NavigationServer3D.RegionGetIterationId(GetRid()) == _bakedRegionIteration)
		{
			return;
		}

		_awaitingRegionUpdate = false;
		SetPhysicsProcess(false);
	}

	/// <summary>
	/// Requests a rebake. Requests made in the same frame, or while a bake is
	/// running, are merged into one bake that reads the scene as it is at the
	/// end of the frame, so every change made in that frame is included.
	/// </summary>
	public void Rebake()
	{
		if (_bakeQueued)
		{
			return;
		}

		_bakeQueued = true;
		if (!_bakeInProgress)
		{
			CallDeferred(MethodName.StartBake);
		}
	}

	private void StartBake()
	{
		if (!IsInsideTree() || _bakeInProgress || !_bakeQueued)
		{
			return;
		}

		_bakeQueued = false;
		_bakeInProgress = true;
		_awaitingRegionUpdate = false;

		NavigationMesh navigationMesh = NavigationMesh;
		var sourceGeometry = new NavigationMeshSourceGeometryData3D();
		Transform3D toRegion = GlobalTransform.AffineInverse();

		AddCorridorGeometry(this, toRegion, sourceGeometry);
		_obstructionsInBake = AddObstacleObstructions(navigationMesh, sourceGeometry, toRegion);

		NavigationServer3D.BakeFromSourceGeometryDataAsync(navigationMesh, sourceGeometry, Callable.From(OnBakeFinished));
	}

	private void OnBakeFinished()
	{
		_bakeInProgress = false;
		LastObstructionCount = _obstructionsInBake;

		if (_bakeQueued)
		{
			// The scene changed while this bake ran; its result is stale.
			CallDeferred(MethodName.StartBake);
			return;
		}

		// The mesh emits "changed" right after this callback, which makes the
		// region rebuild its navigation data from it. The current iteration
		// identifies the data built before that.
		_awaitingRegionUpdate = true;
		_bakedRegionIteration = NavigationServer3D.RegionGetIterationId(GetRid());
		SetPhysicsProcess(true);
	}

	private Node GetObstacleSearchRoot()
	{
		if (ObstacleSearchRoot != null)
		{
			return ObstacleSearchRoot;
		}

		for (Node node = GetParent(); node != null; node = node.GetParent())
		{
			if (node is HillChunk)
			{
				return node;
			}
		}

		return GetParent() ?? this;
	}

	/// <summary>
	/// Adds the meshes of the MeshInstance3D nodes below <paramref name="node"/>
	/// as walkable geometry, in region space.
	/// </summary>
	private static void AddCorridorGeometry(Node node, Transform3D toRegion, NavigationMeshSourceGeometryData3D sourceGeometry)
	{
		foreach (Node child in node.GetChildren())
		{
			if (child is MeshInstance3D meshInstance && meshInstance.Mesh != null)
			{
				Transform3D xform = toRegion * meshInstance.GlobalTransform;
				if (meshInstance.Mesh is PrimitiveMesh primitive)
				{
					// Generated on the CPU. Reading any other mesh back from
					// the RenderingServer stalls rendering; Godot warns.
					sourceGeometry.AddMeshArray(primitive.GetMeshArrays(), xform);
				}
				else
				{
					sourceGeometry.AddMesh(meshInstance.Mesh, xform);
				}
			}

			AddCorridorGeometry(child, toRegion, sourceGeometry);
		}
	}

	private int AddObstacleObstructions(NavigationMesh navigationMesh, NavigationMeshSourceGeometryData3D sourceGeometry, Transform3D toRegion)
	{
		if (string.IsNullOrEmpty(ObstacleGroup) || !sourceGeometry.HasData())
		{
			return 0;
		}

		Node searchRoot = GetObstacleSearchRoot();
		var corridor = new Corridor(sourceGeometry.GetVertices(), sourceGeometry.GetIndices());
		var context = new ObstructionContext
		{
			SourceGeometry = sourceGeometry,
			Corridor = corridor,
			ToRegion = toRegion,
			AgentHeight = navigationMesh.AgentHeight,
			// Obstacles that end within this distance of the corridor still
			// narrow it once the agent radius is applied.
			Reach = ObstaclePadding + navigationMesh.AgentRadius,
			MaxWalkableCos = Mathf.Cos(Mathf.DegToRad(navigationMesh.AgentMaxSlope)),
		};

		int count = 0;
		var visited = new HashSet<CollisionShape3D>();
		foreach (Node obstacle in GetTree().GetNodesInGroup(ObstacleGroup))
		{
			if (obstacle != searchRoot && !searchRoot.IsAncestorOf(obstacle))
			{
				continue;
			}

			if (obstacle is CollisionShape3D ownShape && visited.Add(ownShape) && TryAddShapeObstruction(ownShape, context))
			{
				count++;
			}

			// Searched natively: prop scenes such as houses hold many nodes.
			foreach (Node node in obstacle.FindChildren("*", nameof(CollisionShape3D), true, false))
			{
				if (node is CollisionShape3D shapeNode && visited.Add(shapeNode) && TryAddShapeObstruction(shapeNode, context))
				{
					count++;
				}
			}
		}

		return count;
	}

	private bool TryAddShapeObstruction(CollisionShape3D shapeNode, ObstructionContext context)
	{
		Shape3D shape = shapeNode.Shape;

		// Areas detect overlaps without blocking movement.
		if (shapeNode.Disabled || shape == null || shapeNode.GetParent() is Area3D)
		{
			return false;
		}

		// Instances of a prop share shape resources; read each once per bake.
		if (!context.Shapes.TryGetValue(shape, out ShapeGeometry geometry))
		{
			geometry = ShapeGeometry.Create(shape);
			context.Shapes[shape] = geometry;
		}

		if (geometry == null)
		{
			return false;
		}

		Transform3D toRegion = context.ToRegion * shapeNode.GlobalTransform;
		Aabb bounds = toRegion * geometry.Bounds;

		// Shapes away from the corridor cannot change it.
		Rect2 footprintBounds = new Rect2(bounds.Position.X, bounds.Position.Z, bounds.Size.X, bounds.Size.Z).Grow(context.Reach);
		if (!context.Corridor.TryGetHeightRange(footprintBounds, out float corridorMin, out float corridorMax))
		{
			return false;
		}

		float bandBottom = corridorMin - ObstacleDepthBelowCorridor;
		float bandTop = corridorMax + context.AgentHeight;
		if (bounds.Position.Y > bandTop || bounds.End.Y < bandBottom)
		{
			return false;
		}

		List<Vector3> points = context.Points;
		points.Clear();
		foreach (Vector3 point in geometry.Points)
		{
			points.Add(toRegion * point);
		}

		List<Vector2> footprint = context.Footprint;
		footprint.Clear();
		if (geometry.IsTriangleList)
		{
			AddTriangleSlices(footprint, points, bandBottom, bandTop, context.MaxWalkableCos);
		}
		else
		{
			AddConvexSlice(footprint, points, bandBottom, bandTop);
		}

		Vector3[] obstruction = BuildPaddedHull(footprint, ObstaclePadding);
		if (obstruction == null)
		{
			return false;
		}

		// The band covers every corridor surface the footprint can overlap.
		context.SourceGeometry.AddProjectedObstruction(obstruction, bandBottom, bandTop - bandBottom, false);
		return true;
	}

	/// <summary>
	/// Adds the ground-plane projection of the part of a convex point set
	/// between two heights. That part is the convex hull of the points inside
	/// the band and of the points where segments between two points cross a
	/// band boundary.
	/// </summary>
	private static void AddConvexSlice(List<Vector2> footprint, List<Vector3> points, float bottom, float top)
	{
		for (int i = 0; i < points.Count; i++)
		{
			Vector3 a = points[i];
			AddIfInBand(footprint, a, bottom, top);
			for (int j = i + 1; j < points.Count; j++)
			{
				AddCrossings(footprint, a, points[j], bottom, top);
			}
		}
	}

	/// <summary>
	/// Adds the ground-plane projection of the parts of non-walkable triangles
	/// between two heights. Walkable triangles, such as a driveway ramp, are
	/// surfaces to stand on rather than obstacles.
	/// </summary>
	private static void AddTriangleSlices(List<Vector2> footprint, List<Vector3> points, float bottom, float top, float maxWalkableCos)
	{
		for (int i = 0; i + 2 < points.Count; i += 3)
		{
			Vector3 a = points[i];
			Vector3 b = points[i + 1];
			Vector3 c = points[i + 2];
			Vector3 normal = (b - a).Cross(c - a);
			float length = normal.Length();
			if (length < Epsilon || Mathf.Abs(normal.Y / length) >= maxWalkableCos)
			{
				continue;
			}

			AddIfInBand(footprint, a, bottom, top);
			AddIfInBand(footprint, b, bottom, top);
			AddIfInBand(footprint, c, bottom, top);
			AddCrossings(footprint, a, b, bottom, top);
			AddCrossings(footprint, b, c, bottom, top);
			AddCrossings(footprint, c, a, bottom, top);
		}
	}

	private static void AddIfInBand(List<Vector2> footprint, Vector3 point, float bottom, float top)
	{
		if (point.Y >= bottom && point.Y <= top)
		{
			footprint.Add(new Vector2(point.X, point.Z));
		}
	}

	private static void AddCrossings(List<Vector2> footprint, Vector3 a, Vector3 b, float bottom, float top)
	{
		AddCrossing(footprint, a, b, bottom);
		AddCrossing(footprint, a, b, top);
	}

	private static void AddCrossing(List<Vector2> footprint, Vector3 a, Vector3 b, float height)
	{
		if ((a.Y - height) * (b.Y - height) >= 0f)
		{
			return;
		}

		float t = (height - a.Y) / (b.Y - a.Y);
		Vector3 crossing = a.Lerp(b, t);
		footprint.Add(new Vector2(crossing.X, crossing.Z));
	}

	/// <summary>
	/// Returns the convex hull of the footprint grown by
	/// <paramref name="padding"/>, as ground-plane vertices, or null when the
	/// footprint is empty. Growing each point by a small polygon also gives
	/// thin footprints, such as a wall seen edge-on, an area.
	/// </summary>
	private static Vector3[] BuildPaddedHull(List<Vector2> footprint, float padding)
	{
		if (footprint.Count == 0)
		{
			return null;
		}

		Vector2[] hull = Geometry2D.ConvexHull(footprint.ToArray());
		float outerPadding = Mathf.Max(padding, Epsilon) / Mathf.Cos(Mathf.Pi / PaddingSegments);
		var grown = new Vector2[hull.Length * PaddingSegments];
		for (int i = 0; i < hull.Length; i++)
		{
			for (int j = 0; j < PaddingSegments; j++)
			{
				float angle = Mathf.Tau * j / PaddingSegments;
				grown[(i * PaddingSegments) + j] = hull[i] + new Vector2(Mathf.Cos(angle), Mathf.Sin(angle)) * outerPadding;
			}
		}

		hull = Geometry2D.ConvexHull(grown);

		// The hull repeats its first point at the end.
		int count = hull.Length > 1 && hull[0].IsEqualApprox(hull[^1]) ? hull.Length - 1 : hull.Length;
		if (count < 3)
		{
			return null;
		}

		var vertices = new Vector3[count];
		for (int i = 0; i < count; i++)
		{
			vertices[i] = new Vector3(hull[i].X, 0f, hull[i].Y);
		}

		return vertices;
	}

	private sealed class ObstructionContext
	{
		public NavigationMeshSourceGeometryData3D SourceGeometry;
		public Corridor Corridor;
		public Transform3D ToRegion;
		public float AgentHeight;
		public float Reach;
		public float MaxWalkableCos;
		public readonly Dictionary<Shape3D, ShapeGeometry> Shapes = new();
		public readonly List<Vector3> Points = new();
		public readonly List<Vector2> Footprint = new();
	}

	/// <summary>Points of a collision shape in shape space.</summary>
	private sealed class ShapeGeometry
	{
		/// <summary>
		/// Triangle corners, three per triangle, when
		/// <see cref="IsTriangleList"/>; otherwise points whose convex hull
		/// contains the shape.
		/// </summary>
		public Vector3[] Points;
		public bool IsTriangleList;
		public Aabb Bounds;

		/// <summary>Returns null for shapes that cannot obstruct.</summary>
		public static ShapeGeometry Create(Shape3D shape)
		{
			switch (shape)
			{
				case ConcavePolygonShape3D concave:
					return Create(concave.GetFaces(), true);
				case ConvexPolygonShape3D convex:
					return Create(convex.Points, false);
				case BoxShape3D box:
					return Create(GetBoxPoints(box.Size * 0.5f), false);
				case CylinderShape3D cylinder:
					return Create(GetCylinderPoints(cylinder.Radius, cylinder.Height * 0.5f), false);
				case CapsuleShape3D capsule:
					// Bounded by the cylinder around it.
					return Create(GetCylinderPoints(capsule.Radius, capsule.Height * 0.5f), false);
				case SphereShape3D sphere:
					// Bounded by the cylinder around it.
					return Create(GetCylinderPoints(sphere.Radius, sphere.Radius), false);
				default:
					// Height maps, world boundaries and rays are ground or sensors.
					return null;
			}
		}

		private static ShapeGeometry Create(Vector3[] points, bool isTriangleList)
		{
			if (points == null || points.Length < 3)
			{
				return null;
			}

			var bounds = new Aabb(points[0], Vector3.Zero);
			foreach (Vector3 point in points)
			{
				bounds = bounds.Expand(point);
			}

			return new ShapeGeometry { Points = points, IsTriangleList = isTriangleList, Bounds = bounds };
		}

		private static Vector3[] GetBoxPoints(Vector3 halfSize)
		{
			var points = new Vector3[8];
			for (int i = 0; i < 8; i++)
			{
				points[i] = new Vector3(
					(i & 1) == 0 ? -halfSize.X : halfSize.X,
					(i & 2) == 0 ? -halfSize.Y : halfSize.Y,
					(i & 4) == 0 ? -halfSize.Z : halfSize.Z);
			}

			return points;
		}

		private static Vector3[] GetCylinderPoints(float radius, float halfHeight)
		{
			// The polygon circumscribes the circle, so it never cuts into it.
			float outerRadius = radius / Mathf.Cos(Mathf.Pi / CircleSegments);
			var points = new Vector3[CircleSegments * 2];
			for (int i = 0; i < CircleSegments; i++)
			{
				float angle = Mathf.Tau * i / CircleSegments;
				float x = Mathf.Cos(angle) * outerRadius;
				float z = Mathf.Sin(angle) * outerRadius;
				points[i * 2] = new Vector3(x, -halfHeight, z);
				points[(i * 2) + 1] = new Vector3(x, halfHeight, z);
			}

			return points;
		}
	}

	/// <summary>Walkable source triangles of the region, in region space.</summary>
	private sealed class Corridor
	{
		private readonly List<(Vector3 A, Vector3 B, Vector3 C, Rect2 Bounds)> _triangles = new();

		public Corridor(float[] vertices, int[] indices)
		{
			for (int i = 0; i + 2 < indices.Length; i += 3)
			{
				Vector3 a = GetVertex(vertices, indices[i]);
				Vector3 b = GetVertex(vertices, indices[i + 1]);
				Vector3 c = GetVertex(vertices, indices[i + 2]);
				var bounds = new Rect2(a.X, a.Z, 0f, 0f).Expand(new Vector2(b.X, b.Z)).Expand(new Vector2(c.X, c.Z));
				_triangles.Add((a, b, c, bounds));
			}
		}

		/// <summary>
		/// Gets the lowest and highest corridor surface height over
		/// <paramref name="area"/>, a ground-plane rectangle. Returns false
		/// when no corridor triangle overlaps it.
		/// </summary>
		public bool TryGetHeightRange(Rect2 area, out float min, out float max)
		{
			min = float.MaxValue;
			max = float.MinValue;
			bool found = false;

			foreach (var triangle in _triangles)
			{
				if (!triangle.Bounds.Intersects(area, true))
				{
					continue;
				}

				Rect2 overlap = triangle.Bounds.Intersection(area);
				Vector3 normal = (triangle.B - triangle.A).Cross(triangle.C - triangle.A);
				if (Mathf.Abs(normal.Y) < Epsilon)
				{
					continue;
				}

				// Evaluate the triangle's plane at the corners of the overlap.
				for (int i = 0; i < 4; i++)
				{
					float x = (i & 1) == 0 ? overlap.Position.X : overlap.End.X;
					float z = (i & 2) == 0 ? overlap.Position.Y : overlap.End.Y;
					float y = triangle.A.Y - (((normal.X * (x - triangle.A.X)) + (normal.Z * (z - triangle.A.Z))) / normal.Y);
					min = Mathf.Min(min, y);
					max = Mathf.Max(max, y);
				}

				found = true;
			}

			return found;
		}

		private static Vector3 GetVertex(float[] vertices, int index)
		{
			return new Vector3(vertices[index * 3], vertices[(index * 3) + 1], vertices[(index * 3) + 2]);
		}
	}
}
