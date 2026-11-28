extends Node3D




var color: Color = Color.WHITE:
	set(value):
		color = value
		if material:
			material.albedo_color = color
var force: Vector3
var position_offset: Vector3
var display_force_magnitude: bool

enum direction_axis {
	X,
	Y,
	Z
}

var current_axis: direction_axis

var cyl_mesh: CylinderMesh
var material: StandardMaterial3D

func _ready() -> void:
	cyl_mesh = CylinderMesh.new()
	cyl_mesh.top_radius = 0.01
	cyl_mesh.bottom_radius = 0.05
	cyl_mesh.height = 1.0

	material = StandardMaterial3D.new()
	material.albedo_color = color
	cyl_mesh.material = material

	$Center/Arrow.mesh = cyl_mesh

func _process(_delta: float) -> void:

	visible = true
	update_force_arrow()
	update_force_label()

func update_force_arrow():
	var magnitude = force.length()

	if magnitude < 0.0001:
		$Center/Arrow.visible = false
		return

	$Center/Arrow.visible = true
	var direction = _get_axis_direction()
	var length = magnitude * 0.001

	cyl_mesh.height = length

	$Center/Arrow.basis = Basis(Quaternion(Vector3.UP, direction))
	$Center/Arrow.position = direction * (length / 2.0) + position_offset
	
func update_force_label():
	if display_force_magnitude == true:
		var magnitude = force.length()
		$Center/Force_Magnitude.text = "%.1f" % magnitude
		
func _get_axis_direction():
	if current_axis == direction_axis.X:
		return Vector3(1, 0, 0)
	if current_axis == direction_axis.Y:
		return Vector3(0, 1, 0)
	if current_axis == direction_axis.Z:
		return Vector3(0, 0, 1)
