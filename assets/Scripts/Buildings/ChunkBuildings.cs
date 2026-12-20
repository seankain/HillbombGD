using System;
using System.Collections.Generic;
using Godot;
using HillBomb3d.Buildings.Generation;

namespace HillBomb3d.Buildings
{
	/// <summary>
	/// The generated houses of one chunk. <see cref="Regenerate"/> builds a house on every
	/// <see cref="BuildingLot"/> child from a chunk seed, draws all of them with one
	/// MultiMeshInstance3D per catalog part and fits each lot's pool of collision boxes. Once
	/// the part buffers and the pools have grown it creates no nodes. In the editor the node
	/// previews the houses of <see cref="ChunkSeed"/>. See docs/procedural-houses-design.md,
	/// "Runtime Realization".
	/// </summary>
	[Tool]
	[GlobalClass]
	public partial class ChunkBuildings : Node3D
	{
		/// <summary>Group of the collision bodies, the default of PedestrianNavigationRegion.ObstacleGroup.</summary>
		public const string DefaultObstacleGroup = "PedestrianObstacles";

		// Massing, stoop and two bay stacks: the most boxes a house of the default style needs.
		// A house with more grows its lot's pool.
		private const int CollisionPoolSize = 4;

		// Margins of each house's culling box beyond its massing (m). Cornice moldings rise up to
		// 0.18 m above the roof line; stoops project 1.546 m in front of the facade.
		private const float BoundsAbove = 1f;
		private const float BoundsFront = 2f;

		private const string HousesNodeName = "Houses";

		private readonly List<BuildingLot> _lots = [];
		private readonly List<HouseBlueprint> _blueprints = [];
		private readonly List<bool> _built = [];
		private readonly List<HouseCollision> _collision = [];

		private int _chunkSeed = 1;
		private bool _showPreview = true;
		private HousePieceCatalog _catalog;
		private HouseStyleResource _style;

		private HousePieceCatalog _watchedCatalog;
		private HouseStyleResource _watchedStyle;
		private Node3D _housesRoot;
		private HousePartBatches _batches;
		private string _catalogError;
		private string _styleError;
		private bool _initialized;
		private bool _previewQueued;

		/// <summary>
		/// Seed of the houses built when the node is ready, unless <see cref="Regenerate"/> ran
		/// before, and of the editor preview.
		/// </summary>
		[Export]
		public int ChunkSeed
		{
			get => _chunkSeed;
			set
			{
				_chunkSeed = value;
				QueuePreview();
			}
		}

		/// <summary>Previews the houses in the editor.</summary>
		[Export]
		public bool ShowPreview
		{
			get => _showPreview;
			set
			{
				_showPreview = value;
				QueuePreview();
			}
		}

		/// <summary>Catalog of the pieces; <see cref="HousePieceCatalog.DefaultPath"/> when empty.</summary>
		[Export]
		public HousePieceCatalog Catalog
		{
			get => _catalog;
			set
			{
				_catalog = value;
				QueuePreview();
			}
		}

		/// <summary>
		/// Grammar parameters of the houses; <see cref="HouseStyleResource.DefaultPath"/> when
		/// empty, and <see cref="HouseStyle.CreateDefault"/> when that file does not exist either.
		/// </summary>
		[Export]
		public HouseStyleResource Style
		{
			get => _style;
			set
			{
				_style = value;
				QueuePreview();
			}
		}

		/// <summary>
		/// Group of the lots' collision bodies. PedestrianNavigationRegion cuts the members of its
		/// ObstacleGroup out of the pedestrian corridor.
		/// </summary>
		[Export]
		public string ObstacleGroup { get; set; } = DefaultObstacleGroup;

		/// <summary>The lots in tree order. A lot's index enters its seed.</summary>
		public IReadOnlyList<BuildingLot> Lots => _lots;

		/// <summary>Blueprint of each lot from the last regeneration, in the order of <see cref="Lots"/>.</summary>
		public IReadOnlyList<HouseBlueprint> Blueprints => _blueprints;

		/// <summary>Null before the first regeneration and while the catalog is unusable.</summary>
		public HousePartBatches Batches => _batches;

		/// <summary>Collision of each lot, in the order of <see cref="Lots"/>; empty in the editor.</summary>
		public IReadOnlyList<HouseCollision> Collision => _collision;

		public uint LastSeed { get; private set; }

		/// <summary>Pieces placed by the last regeneration.</summary>
		public int LastPieceCount { get; private set; }

		/// <summary>Duration of the last regeneration, from <see cref="Time.GetTicksUsec"/>.</summary>
		public ulong LastRegenerationUsec { get; private set; }

		public override void _EnterTree()
		{
			if (Engine.IsEditorHint())
			{
				SetNotifyLocalTransform(true);
				QueuePreview();
			}
		}

		public override void _ExitTree()
		{
			_watchedCatalog = ChangedSignal.Rewatch(_watchedCatalog, null, QueuePreviewCallable);
			_watchedStyle = ChangedSignal.Rewatch(_watchedStyle, null, QueuePreviewCallable);
		}

		public override void _Ready()
		{
			// A ChunkCycler that became ready before this node has placed the houses already;
			// building ChunkSeed now would replace them.
			if (!Engine.IsEditorHint() && !_initialized)
			{
				Regenerate(unchecked((uint)_chunkSeed));
			}
		}

		public override void _Notification(int what)
		{
			if (what == NotificationLocalTransformChanged)
			{
				UpdateConfigurationWarnings();
			}
			else if (what == NotificationChildOrderChanged)
			{
				// A lot's index enters its seed.
				QueuePreview();
			}
		}

		public override string[] _GetConfigurationWarnings()
		{
			List<string> warnings = [];
			if (!Scale.IsEqualApprox(Vector3.One))
			{
				warnings.Add("Scale must be 1: it would scale the houses and their collision boxes.");
			}

			bool hasLot = false;
			foreach (Node child in GetChildren())
			{
				hasLot |= child is BuildingLot;
			}

			if (!hasLot)
			{
				warnings.Add("Add BuildingLot children: each holds one house.");
			}

			// A C# assembly reload restores null strings as empty ones.
			if (!string.IsNullOrEmpty(_catalogError))
			{
				warnings.Add(_catalogError);
			}

			if (!string.IsNullOrEmpty(_styleError))
			{
				warnings.Add(_styleError);
			}

			return warnings.ToArray();
		}

		/// <summary>
		/// Builds the house of every lot from <paramref name="chunkSeed"/>, draws the houses and
		/// fits the collision boxes. A lot that no archetype fits keeps no house and reports the
		/// error as its configuration warning. Call from the main thread.
		/// </summary>
		public void Regenerate(uint chunkSeed)
		{
			ulong start = Time.GetTicksUsec();
			if (!_initialized)
			{
				Initialize();
			}

			if (_batches == null)
			{
				return;
			}

			LastSeed = chunkSeed;
			_batches.Clear();
			HouseGenerator generator = LoadGenerator();
			Aabb bounds = new();
			bool hasBounds = false;
			int pieceCount = 0;
			for (int i = 0; i < _lots.Count; i++)
			{
				BuildingLot lot = _lots[i];
				HouseBlueprint blueprint = _blueprints[i];
				HouseCollision collision = (i < _collision.Count) ? _collision[i] : null;
				if (generator == null)
				{
					// An unusable style is reported on this node, not on the lots.
					lot.SetHouseError(null);
					_built[i] = false;
					collision?.Clear();
					continue;
				}

				string error = null;
				try
				{
					generator.Generate(lot.ToLotSpec(), lot.ResolveSeed(chunkSeed, i), blueprint);
				}
				catch (ArgumentException e)
				{
					error = e.Message;
				}

				lot.SetHouseError(error);
				_built[i] = error == null;
				if (error != null)
				{
					collision?.Clear();
					continue;
				}

				Transform3D lotTransform = lot.Transform;
				_batches.AddHouse(blueprint, lotTransform);
				collision?.Apply(blueprint);
				pieceCount += blueprint.Pieces.Count;
				Aabb house = lotTransform * HouseBounds(lot, blueprint);
				bounds = hasBounds ? bounds.Merge(house) : house;
				hasBounds = true;
			}

			// Set before the upload, so the engine never computes the box from the instances.
			_batches.SetCustomAabb(bounds);
			_batches.Commit();
			LastPieceCount = pieceCount;
			LastRegenerationUsec = Time.GetTicksUsec() - start;
		}

		/// <summary>Whether the last regeneration built a house on the lot at <paramref name="index"/>.</summary>
		public bool HasHouse(int index) => (index >= 0) && (index < _built.Count) && _built[index];

		/// <summary>Queues a rebuild of the editor preview; does nothing outside the editor.</summary>
		internal void QueuePreview()
		{
			if (!Engine.IsEditorHint() || _previewQueued || !IsInsideTree())
			{
				return;
			}

			_previewQueued = true;
			Callable.From(RebuildPreview).CallDeferred();
		}

		private Callable QueuePreviewCallable => new(this, MethodName.QueuePreview);

		// Runtime setup: the lots, the part batches and one collision pool per lot. On an
		// unusable catalog the error is reported once and the chunk stays empty.
		private void Initialize()
		{
			_initialized = true;
			CollectLots();
			HousePartSet parts = LoadParts(out string error);
			SetCatalogError(error);
			if (parts == null)
			{
				return;
			}

			CreateBatches(parts);
			if (!Engine.IsEditorHint())
			{
				foreach (BuildingLot lot in _lots)
				{
					_collision.Add(new HouseCollision(lot, CollisionPoolSize, ObstacleGroup));
				}
			}
		}

		private void RebuildPreview()
		{
			_previewQueued = false;
			if (!IsInsideTree())
			{
				return;
			}

			if (_housesRoot == null)
			{
				FreeStaleNodes();
			}

			CollectLots();
			HousePartSet parts = null;
			string error = null;
			if (_showPreview)
			{
				parts = LoadParts(out error);
			}

			SetCatalogError(error);
			if (parts == null)
			{
				if (_housesRoot != null)
				{
					_housesRoot.Visible = false;
				}

				return;
			}

			if (_batches?.Parts != parts)
			{
				CreateBatches(parts);
			}

			_initialized = true;
			_housesRoot.Visible = true;
			Regenerate(unchecked((uint)_chunkSeed));
		}

		private void CollectLots()
		{
			_lots.Clear();
			foreach (Node child in GetChildren())
			{
				if (child is BuildingLot lot)
				{
					_lots.Add(lot);
				}
			}

			while (_blueprints.Count < _lots.Count)
			{
				_blueprints.Add(new HouseBlueprint());
				_built.Add(false);
			}

			if (_blueprints.Count > _lots.Count)
			{
				_blueprints.RemoveRange(_lots.Count, _blueprints.Count - _lots.Count);
				_built.RemoveRange(_lots.Count, _built.Count - _lots.Count);
			}
		}

		private HousePartSet LoadParts(out string error)
		{
			HousePieceCatalog catalog = HousePieceCatalog.OrDefault(_catalog);
			if (Engine.IsEditorHint())
			{
				_watchedCatalog = ChangedSignal.Rewatch(_watchedCatalog, catalog, QueuePreviewCallable);
			}

			if (catalog == null)
			{
				error = $"No house piece catalog: set Catalog or provide {HousePieceCatalog.DefaultPath}.";
				return null;
			}

			try
			{
				error = null;
				return catalog.GetPartSet();
			}
			catch (InvalidOperationException e)
			{
				error = e.Message;
				return null;
			}
		}

		private void CreateBatches(HousePartSet parts)
		{
			if (_housesRoot == null)
			{
				_housesRoot = new Node3D { Name = HousesNodeName };
				AddChild(_housesRoot, false, InternalMode.Back);
			}
			else
			{
				// Also frees the nodes of batches that a C# assembly reload dropped: the reload
				// restores _housesRoot, a Godot object, but not _batches.
				foreach (Node child in _housesRoot.GetChildren(true))
				{
					_housesRoot.RemoveChild(child);
					child.QueueFree();
				}
			}

			_batches = new HousePartBatches(parts, _housesRoot);
		}

		// Houses nodes that this instance does not reference, left by an earlier instance of
		// the script whose fields were not restored. They have no owner, so they are never saved.
		private void FreeStaleNodes()
		{
			foreach (Node child in GetChildren(true))
			{
				if ((child.Name == HousesNodeName) && (child.Owner == null) && (child != _housesRoot))
				{
					RemoveChild(child);
					child.QueueFree();
				}
			}
		}

		// The generator of the style in use, or null when the style is unusable; the error is
		// reported on this node. In the editor a change of the style rebuilds the preview.
		private HouseGenerator LoadGenerator()
		{
			HouseStyleResource style = HouseStyleResource.OrDefault(_style);
			if (Engine.IsEditorHint())
			{
				_watchedStyle = ChangedSignal.Rewatch(_watchedStyle, style, QueuePreviewCallable);
			}

			HouseGenerator generator = HouseStyleResource.GeneratorFor(style, out string error);
			SetStyleError(error);
			return generator;
		}

		private void SetCatalogError(string error)
		{
			if (error != _catalogError)
			{
				_catalogError = error;
				ReportError(error);
			}
		}

		private void SetStyleError(string error)
		{
			if (error != _styleError)
			{
				_styleError = error;
				ReportError(error);
			}
		}

		private void ReportError(string error)
		{
			UpdateConfigurationWarnings();
			if (error != null)
			{
				GD.PushWarning($"{Name}: {error}");
			}
		}

		// Box around a house in lot space: the lot width, the massing from its bottom to the
		// parapet top, and the massing depth plus the projections in front of the facade.
		private static Aabb HouseBounds(BuildingLot lot, HouseBlueprint blueprint)
		{
			float halfWidth = 0.5f * lot.LotWidth;
			float bottom = (float)blueprint.Bottom;
			float top = (float)blueprint.Top + BoundsAbove;
			float depth = (float)blueprint.Depth;
			return new Aabb(new Vector3(-halfWidth, bottom, -depth), new Vector3(2f * halfWidth, top - bottom, depth + BoundsFront));
		}
	}
}
