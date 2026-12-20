using Godot;

namespace HillBomb3d.Buildings
{
	/// <summary>How a catalog part is shaded.</summary>
	public enum HousePartShading
	{
		/// <summary>The catalog's paint material: palette cells replaced by the house's paint.</summary>
		Paint,

		/// <summary>The materials imported with the mesh.</summary>
		Imported,

		/// <summary>The part's <see cref="HousePartDef.MaterialOverride"/>.</summary>
		Override,
	}

	/// <summary>One mesh node of a catalog piece. Each part is drawn by its own MultiMesh.</summary>
	[Tool]
	[GlobalClass]
	public partial class HousePartDef : Resource
	{
		private string _label = string.Empty;
		private string _meshNode = string.Empty;
		private HousePartShading _shading = HousePartShading.Paint;
		private Material _materialOverride;

		/// <summary>Appended to the piece name to name the part, for example "Sash" in "WindowSash".</summary>
		[Export]
		public string Label
		{
			get => _label;
			set
			{
				_label = value ?? string.Empty;
				EmitChanged();
			}
		}

		/// <summary>Path of the <see cref="MeshInstance3D"/> relative to the root of the source scene.</summary>
		[Export]
		public string MeshNode
		{
			get => _meshNode;
			set
			{
				_meshNode = value ?? string.Empty;
				EmitChanged();
			}
		}

		[Export]
		public HousePartShading Shading
		{
			get => _shading;
			set
			{
				_shading = value;
				EmitChanged();
			}
		}

		/// <summary>Material of every surface when <see cref="Shading"/> is <see cref="HousePartShading.Override"/>.</summary>
		[Export]
		public Material MaterialOverride
		{
			get => _materialOverride;
			set
			{
				_materialOverride = value;
				EmitChanged();
			}
		}
	}
}
