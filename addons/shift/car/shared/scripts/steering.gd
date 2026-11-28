## Front wheel steering with optionally customizable Ackermann geometry.
##
## [b]Pipeline (see [method steering_proccess]):[/b][br]
## 1. Read the input and convert it to a steering angle, limited to the maximum
## tire angle.[br]
## 2. Compute the ideal inner and outer wheel angles for that turn.[br]
## 3. Blend between parallel steering and full Ackermann, and assign the angles
## to the front left and front right wheels.[br]
## 4. Rotate the wheel nodes toward their target angles.
##
## [b]Input actions used:[/b] [code]"SteerLeft"[/code] and
## [code]"SteerRight"[/code] (each 0..1).
##
## [b]Units:[/b] all angles inside this script are in radians. The tuning values
## ([code]steering_wheel_travel[/code], [code]max_tire_turn_angle[/code]) are
## stored in degrees and converted here. A positive angle is a turn to the left.
##
## [b]Requirements for the [code]car[/code] node:[/b] it must have the members
## [code]fl_wheel[/code] and [code]fr_wheel[/code], which are the front left and
## front right wheel nodes whose [code]rotation.y[/code] is the steering angle.
extends Node


## Runs one step of the steering simulation.
##
## Call this once per physics frame. It updates the steering runtime data
## ([code]input_turn[/code], [code]max_angle[/code], [code]steering_amount[/code],
## [code]inner[/code], [code]outer[/code], [code]target_fl[/code],
## [code]target_fr[/code]) and rotates the front wheel nodes on [param car].
##
## [param delta] is the time step in seconds.[br]
## [param steering_data] is the runtime steering state (read and written).[br]
## [param car] is the car body that owns the front wheel nodes
## ([code]fl_wheel[/code] and [code]fr_wheel[/code]).[br]
## [param values] is the car tuning resource.
##
func steering_proccess(delta: float, steering_data: RuntimeData.Steering, car: RigidBody3D, values: Resource, steering: float) -> void:
	
	_steering_input_calc(values, steering_data, steering)
	_inner_outer_turn_calc(values, steering_data)
	_ackermann_target_calc(values, steering_data)
	_apply_wheel_steering(delta, values, steering_data, car)


## Reads the steering input and converts it to a steering angle.
##
## Sets these fields on [param steering_data]:[br]
## - [code]input_turn[/code]: [code]SteerLeft - SteerRight[/code], from -1.0
## (full right) to 1.0 (full left).[br]
## - [code]max_angle[/code]: [code]max_tire_turn_angle[/code] converted to
## radians.[br]
## - [code]steering_amount[/code]: the requested tire angle in radians. It is the
## steering wheel travel ([code]steering_wheel_travel[/code], converted from
## degrees) scaled by the input and divided by [code]steering_ratio[/code], then
## clamped to the range [code]-max_angle[/code] to [code]max_angle[/code].
##
## [code]max_angle[/code] is assigned before the clamp so that the clamp uses the
## current tuning value.
func _steering_input_calc(values: Resource, steering_data: RuntimeData.Steering, steering: float) -> void:
	
	steering_data.input_turn = steering
	steering_data.max_angle = deg_to_rad(values.max_tire_turn_angle)
	steering_data.steering_amount = clampf(
		(steering_data.input_turn * deg_to_rad(values.steering_wheel_travel)) / values.steering_ratio,
		-steering_data.max_angle,
		steering_data.max_angle
	)


## Calculates the ideal Ackermann angles for the inner and outer front wheel.
func _inner_outer_turn_calc(values: Resource, steering_data: RuntimeData.Steering) -> void:
	
	if abs(steering_data.steering_amount) < 0.0001:
		steering_data.inner = 0.0
		steering_data.outer = 0.0
		return

	var L = values.wheel_base
	var W = values.track
	var R = L / tan(abs(steering_data.steering_amount))

	steering_data.inner = atan(L / (R - W * 0.5))
	steering_data.outer = atan(L / (R + W * 0.5))


## Chooses the target steering angle of each front wheel.
func _ackermann_target_calc(values: Resource, steering_data: RuntimeData.Steering) -> void:
	
	if steering_data.steering_amount > 0.0:
		steering_data.target_fr = lerp(steering_data.steering_amount, steering_data.inner, values.ackermann_factor) # left
		steering_data.target_fl = lerp(steering_data.steering_amount, steering_data.outer, values.ackermann_factor)
	else:
		steering_data.target_fl = lerp(steering_data.steering_amount, -steering_data.inner, values.ackermann_factor)
		steering_data.target_fr = lerp(steering_data.steering_amount, -steering_data.outer, values.ackermann_factor) # r

## Rotates the front wheel nodes toward their target steering angles.
func _apply_wheel_steering(delta: float, values: Resource, steering_data: RuntimeData.Steering, car: RigidBody3D) -> void:
	
	car.fl_wheel.rotation.y = move_toward(
		car.fl_wheel.rotation.y,
		steering_data.target_fl,
		values.tire_turn_speed * delta
	)
	car.fr_wheel.rotation.y = move_toward(
		car.fr_wheel.rotation.y,
		steering_data.target_fr,
		values.tire_turn_speed * delta
	)
