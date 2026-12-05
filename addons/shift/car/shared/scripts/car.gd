# Note: All comments are to explain the code below the comment like this one.
# Note: why the hell did i make a comment for basic logic
# Note: idk man i just work here
# Note: realized i shouldnt spam comments to learn.
## Main vehicle controller that ties all the car simulation scripts together.
##
## Attach this script to the car's [RigidBody3D]. It creates the shared runtime
## data objects and one instance of each simulation script (steering_data,
## transmission, suspension, tire model, motor, brake, assists), and runs them in
## the right order every physics frame. It also sets up and updates the optional
## debug force arrows. The simulation itself lives in those scripts; this script
## only creates them, connects them and decides the order.
##
## [b]Minimum working scene structure:[/b]
## [codeblock]
## Car (RigidBody3D)              <- this script is attached here
## ├── CollisionShape3D
## ├── FrontLeftRay (RayCast3D)
## │   └── Node3D                 <- wheel mesh holder
## ├── FrontRightRay (RayCast3D)
## │   └── Node3D
## ├── RearRightRay (RayCast3D)
## │   └── Node3D
## └── RearLeftRay (RayCast3D)
##     └── Node3D
## [b]Setup in the editor:[/b][br]
## - Assign the car input controller resource ([PlayerInput]) to [member Input Controller].[br]
## - Assign the car tuning resource ([CarValues]) to [member values].[br]
## - Fill [member wheels] with the four wheel [RayCast3D] nodes [b]in this
## order: front left, front right, rear right, rear left[/b]. Each ray must have
## its wheel mesh as its first child.[br]
## - Point each ray down. The length of its [code]target_position[/code] is the
## suspension's fully extended length, and the tire code treats the ray's local
## -Z direction as the wheel's forward direction.
extends RigidBody3D

## The car tuning resource that holds all settings: suspension, steering,
## brakes, engine, transmission, wheels, tires and debug options. It must be
## assigned in the editor.
@export var values: Resource
## The car input controller resource that holds all inputs: keyboard and controller. It must be
## assigned in the editor.
@export var input_controller: Resource
## The rate at which the whole game updates.
## Higher values lead to smoother and more accurate results at the cost of performance.
## Lower values lead to choppier and less accurate results but with better performance
@export var physics_hz: int = 240
## A reference to this node, passed to the simulation scripts as the car body.
var car = self

	################
	# Runtime Data #
	################

## Runtime state of the engine_data and clutch.
var engine_data := RuntimeData.Motor.new()
## Runtime state of the gearbox.
var transmission_data := RuntimeData.Transmission.new()
## Runtime state of the wheels and tires.
var wheel_data := RuntimeData.Wheels.new()
## Runtime state of the suspension.
var suspension_data := RuntimeData.Suspension.new()
## Runtime state of the brakes.
var brake_data := RuntimeData.Brake.new()
## Runtime state of the steering_data.
var steering_data := RuntimeData.Steering.new()
## Runtime state of assists.
var assists_data := RuntimeData.Assists.new()
var sounds_data := RuntimeData.Sounds.new()

	###########
	# SCRIPTS #
	###########

## Script resource of the steering_data logic.
var steering_script = preload("steering.gd")
## Script resource of the transmission logic.
var transmission_script = preload("transmission.gd")
## Script resource of the suspension logic.
var suspension_script = preload("suspension.gd")
## Script resource of the brush tire model.
var brush_model_script = preload("brush_tire.gd")
## Script resource of the engine_data and drivetrain logic.
var motor_script = preload("motor.gd")
## Script resource of the brake logic.
var brake_script = preload("brake.gd")
## Script resource of the driver assists (ABS and traction control).
var assists_script = preload("assists.gd")
## Script resource of the aerodynamics logic.
var aerodynamics_script = preload("aerodynamics.gd")
## Script resource of the sound logic.
var sounds_script = preload("sounds.gd")

## Steering logic instance.
var steering = steering_script.new()
## Transmission logic instance.
var transmission = transmission_script.new()
## Suspension logic instance.
var suspension = suspension_script.new()
## Brush tire model instance. Calculates the tire forces and the wheel spin.
var brush_model = brush_model_script.new()
## Engine and drivetrain logic instance.
var motor = motor_script.new()
## Brake logic instance.
var brake = brake_script.new()
## Driver assist (ABS and traction control) logic instance.
var assists = assists_script.new()
## Aerodynamics instance.
var aerodynamics = aerodynamics_script.new()
## Sounds player and manager instance.
var sounds = sounds_script.new()

	##########
	# WHEELS #
	##########
	
## The four wheel raycasts, which must be assigned in the editor in the order
## front left, front right, rear right, rear left. Each ray must have its wheel
## mesh as its first child.
@export var wheels: Array[RayCast3D]

## Front left wheel ray ([code]wheels[0][/code]).
@onready var fl_wheel = wheels[0]
## Front right wheel ray ([code]wheels[1][/code]).
@onready var fr_wheel = wheels[1]
## Rear right wheel ray ([code]wheels[2][/code]).
@onready var rl_wheel = wheels[2]
## Rear left wheel ray ([code]wheels[3][/code]).
@onready var rr_wheel = wheels[3]

## Front left wheel mesh, the first child of its ray. The suspension script moves
## it to the ground contact point.
@onready var fl_wheel_mesh = fl_wheel.get_child(0)
## Front right wheel mesh, the first child of its ray.
@onready var fr_wheel_mesh = fr_wheel.get_child(0)
## Rear right wheel mesh, the first child of its ray.
@onready var rr_wheel_mesh = rr_wheel.get_child(0)
## Rear left wheel mesh, the first child of its ray.
@onready var rl_wheel_mesh = rl_wheel.get_child(0)

	#########
	# DEBUG #
	#########
	
## Scene of one debug force arrow. One arrow of each kind is created per wheel.
var force_arrow_scene = load("res://addons/shift/ui/debug/force_debug.tscn")

## Debug arrows that show the suspension force of each wheel.
var debug_suspension = []
## Debug arrows that show the longitudinal tire force of each wheel.
var debug_longtiude = []
## Debug arrows that show the lateral tire force of each wheel.
var debug_lateral = []

## Prepares the car when it enters the scene tree.
func _ready() -> void:

	contact_monitor = true
	max_contacts_reported = 4
	center_of_mass_mode = RigidBody3D.CENTER_OF_MASS_MODE_CUSTOM
	linear_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
	linear_damp = 0.0
	Engine.physics_ticks_per_second = physics_hz
	
	
	for i in range(wheels.size()):
		wheels[i].set_meta("wheel_index", i) # wheel identification

	if values.debug == true:
		var mesh_wheels = [fl_wheel_mesh, fr_wheel_mesh, rl_wheel_mesh, rr_wheel_mesh]

		for i in range(wheels.size()):
			var offset = -values.position_offset if (i == 0 or i == 3) else values.position_offset

			var suspension_arrow = force_arrow_scene.instantiate()
			mesh_wheels[i].add_child(suspension_arrow)
			suspension_arrow.color = values.suspension_arrow_color
			suspension_arrow.position_offset = offset
			suspension_arrow.display_force_magnitude = values.display_force_magnitude
			suspension_arrow.current_axis = suspension_arrow.direction_axis.Y
			debug_suspension.append(suspension_arrow)

			var longitude_arrow = force_arrow_scene.instantiate()
			mesh_wheels[i].add_child(longitude_arrow)
			longitude_arrow.color = values.longitude_arrow_color
			longitude_arrow.position_offset = offset
			longitude_arrow.display_force_magnitude = values.display_force_magnitude
			longitude_arrow.current_axis = longitude_arrow.direction_axis.Z
			debug_longtiude.append(longitude_arrow)

			var lateral_arrow = force_arrow_scene.instantiate()
			mesh_wheels[i].add_child(lateral_arrow)
			lateral_arrow.color = values.lateral_arrow_color
			lateral_arrow.position_offset = offset
			lateral_arrow.display_force_magnitude = values.display_force_magnitude
			lateral_arrow.current_axis = lateral_arrow.direction_axis.X
			debug_lateral.append(lateral_arrow)
	
	transmission_data.current_gear_ratio = values.gear_ratio[transmission_data.current_gear]
	
	if input_controller.has_method("set_input"):
		input_controller.set_input()
	
## Runs each step of the whole car simulation. Called by Godot every physics frame.
## [param delta] is the time step in seconds.
func _physics_process(delta: float) -> void:
	
	input_controller.poll() # independent 
	
	aerodynamics.aerodynamics_process(values, car, wheels) # idependent
	
	transmission.transmission_process(delta, transmission_data, values, input_controller.shift_up, input_controller.shift_down, input_controller.clutch) # independent
	
	for wheel in wheels:
		suspension.suspension_proccess(wheel, suspension_data, car, values) # independent
	
	steering.steering_proccess(delta, steering_data, car, values, input_controller.steering) # independent
	brake.brake_process(delta, brake_data, assists_data, values, input_controller.brake) # requires abs and tc

	for wheel in wheels:
		if values.TireModel == values.TireModelType.Brush_Model:
			brush_model.get_wheel_forces(wheel, wheel_data, suspension_data, car, values) # requires wheel angular velocity, motor, suspension
		
	motor.motor_process(delta, engine_data, transmission_data, wheel_data, values, input_controller.throttle, input_controller.clutch) # requires wheel angular velocity, wheel forces, transmission
	
	for wheel in wheels:
		if values.TireModel == values.TireModelType.Brush_Model:
			brush_model.get_wheel_angular_velocity(car, wheel, delta, wheel_data, engine_data, brake_data, suspension_data, values) # requires wheel forces, suspension, motor, brakes

	assists.abs_proccess(delta, assists_data, brake_data, wheel_data, values)
	assists.tc_proccess(delta, assists_data, brake_data, engine_data, wheel_data, values)
	
	sounds.sound_player_process(sounds_data, values, wheels, car, engine_data, wheel_data)
	
	if values.debug == true:
			
		for i in range(debug_suspension.size()):
			debug_suspension[i].force = suspension_data.wheel_spring_force[i]
		for i in range(debug_longtiude.size()):
			debug_longtiude[i].force = wheel_data.longitude_force_vector[i]
		for i in range(debug_lateral.size()):
			debug_lateral[i].force = wheel_data.lateral_force_vector[i]
