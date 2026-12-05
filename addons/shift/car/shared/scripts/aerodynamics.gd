## Aerodynamic drag and downforce/lift calculation.
##
## [b]Pipeline (see [method aerodynamics_process]):[/b][br]
## 1. Applies drag friction
## 2. Applies downforce/lift
##
## [b]Units:[/b] Newtons, meters/s, and meters.
extends Node

## Runs one simulation step of the whole engine and drivetrain model.
##
## Call this once per physics frame.
##
## [param values] is the vehicle tuning resource.
## [param car] is the vehicle RigidBody3D.
## [param wheels] is the vehicle's array of raycast wheels.
func aerodynamics_process(values: Resource, car: RigidBody3D, wheels: Array[RayCast3D]):
	
	_drag(values, car)
	_lift_and_downforce(values, car, wheels)

## Calculates aerodynamic drag and applies.
func _drag(values: Resource, car: RigidBody3D):
	
	var force = -(0.5 * values.air_density * car.linear_velocity * car.linear_velocity.length() * values.drag_coefficient * values.drag_frontal_area)
	car.apply_central_force(force)

## Calculates aerodynamic lift/downforce and applies.
func _lift_and_downforce(values: Resource, car: RigidBody3D, wheels: Array[RayCast3D]):
	
	var force = 0.5 * values.air_density * car.linear_velocity.length_squared() * values.downforce_lift_coefficient * values.downforce_lift_area

	var front_z = INF
	var rear_z = -INF
	for wheel in wheels:
		var z = car.to_local(wheel.global_position).z
		front_z = min(front_z, z)
		rear_z = max(rear_z, z)

	var cop_z = lerp(rear_z, front_z, values.aero_balance_front)
	var local_point = Vector3(0.0, 0.0, cop_z)

	var offset = car.global_transform.basis * (local_point - car.center_of_mass)
	car.apply_force(car.global_transform.basis.y * force, offset)
