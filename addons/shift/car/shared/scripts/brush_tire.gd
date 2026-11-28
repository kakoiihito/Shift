## Tire forces and wheel spin for one raycast wheel, using a brush tire model.
##
## It keeps no state of its own: everything is stored in the shared wheel
## runtime data, and the settings come from the car tuning resource. The load on
## the tire comes from the suspension script, so that must run first.
##
## [b]Pipeline (see [method _get_wheel_forces]):[/b][br]
## 1. Calculate necessary values across all functions
## 2. Calculate slip angle and ratio
## 3. Calculate raw slip forces
## 4. Calculate total slip forces with friction limit
## 5. Divide into longitude and lateral forces
## 6. Calculate into force vectors and apply
##
## [b]Requirements:[/b][br]
## - The ray must have a [code]"wheel_index"[/code] meta value (0 = front left,
## 1 = front right, 2 = rear left, 3 = rear right).[br]
## - The ray's local axes define the tire direction: [code]-Z[/code] is forward
## (rolling direction), [code]X[/code] is sideways. For front wheels the ray must
## turn with the steering for the slip angle to be correct.[br]
## - The suspension runtime data must provide [code]wheel_spring_force[/code],
## which is used as the tire's normal load.
##
## [b]Units:[/b] meters, seconds, newtons, N·m, rad/s and kg·m².
extends RayCast3D


## Returns the velocity of the car body at a point in world space.
##
## [param point] is the world-space position to evaluate.[br]
## [param car] is the rigid body.
##
## Returns the world-space velocity in m/s.
func _get_point_velocity(point: Vector3, car: RigidBody3D) -> Vector3:
	return car.linear_velocity + car.angular_velocity.cross(point - car.global_position)


## Calculates the tire forces for one wheel and applies them to the car.
##
## Call this once per physics frame for each wheel.
##
## [param wheel] is the wheel's raycast (normally this node).[br]
## [param wheel_data] is the runtime wheel state (read and written).[br]
## [param suspension_data] is the runtime suspension state, read for the normal
## load.[br]
## [param car] is the car body that the force acts on.[br]
## [param values] is the car tuning resource.
func get_wheel_forces(wheel: RayCast3D, wheel_data: RuntimeData.Wheels, suspension_data: RuntimeData.Suspension, car: RigidBody3D, values: Resource):
	
	var wheel_index = wheel.get_meta("wheel_index")
	
	_core_values_calc(wheel, wheel_data, car, wheel_index, values, suspension_data)

	if not wheel.is_colliding():
		return

	_slip_calc(wheel_data, wheel_index)
	_slip_force_calc(wheel_data, wheel_index, values)
	_total_force_calc(wheel_data, wheel_index, values)
	_force_split_calc(wheel_data, wheel_index)
	_force_vector_calc(wheel, wheel_data, wheel_index, car)


## Measures the speeds and the load that the rest of the tire model needs.
##
## Sets these fields on [param wheel_data]:[br]
## - [code]side_velocity[/code]: the car's velocity at the wheel along the wheel's
## sideways axis (local X), in m/s.[br]
## - [code]forward_speed[/code]: the car's velocity at the wheel along the wheel's
## forward axis (local -Z), in m/s.[br]
## - [code]wheel_surface_speed[/code]: how fast the tire's surface moves, which is
## [code]wheel_angular_velocity * wheel_radius[/code], in m/s.[br]
## - [code]normal_load[i][/code]: the tire's load, taken as the length of the
## wheel's spring force vector from the suspension, in N.
func _core_values_calc(wheel: RayCast3D, wheel_data: RuntimeData.Wheels, car: RigidBody3D, wheel_index: int, values: Resource, suspension_data: RuntimeData.Suspension):
	
	var velocity_at_wheel = _get_point_velocity(wheel.global_position, car)
	wheel_data.side_velocity = velocity_at_wheel.dot(wheel.global_transform.basis.x)
	wheel_data.forward_speed = velocity_at_wheel.dot(-wheel.global_transform.basis.z)
	wheel_data.wheel_surface_speed = wheel_data.wheel_angular_velocity[wheel_index] * values.wheel_radius
	wheel_data.normal_load[wheel_index] = suspension_data.wheel_spring_force[wheel_index].length()


## Calculates the slip angle and slip ratio of one wheel.
##
## Results are stored in [code]slip_angle[i][/code] and [code]slip_ratio[i][/code].
##
func _slip_calc(wheel_data: RuntimeData.Wheels, wheel_index: int):
	
	if abs(wheel_data.forward_speed) < 0.001:
		wheel_data.slip_angle[wheel_index] = 0.0
		wheel_data.slip_ratio[wheel_index] = 0.0
	else:
		wheel_data.slip_angle[wheel_index] = -(atan(wheel_data.side_velocity / abs(wheel_data.forward_speed)))
		wheel_data.slip_ratio[wheel_index] = (wheel_data.wheel_surface_speed - wheel_data.forward_speed) / abs(wheel_data.forward_speed)


## Converts the slip into force values with the tire slip stiffness (the
## linear part of the brush model).
##
## Sets these fields on [param wheel_data], all in newtons:[br]
## - [code]slip_force_x[i][/code]: [code]brush_Csx * slip_ratio[/code]
## (longitudinal).[br]
## - [code]slip_force_y[i][/code]: [code]brush_Csy * tan(slip_angle)[/code]
## (lateral).[br]
## - [code]s_combined[i][/code]: the length of the two, [code]√(x² + y²)[/code].
func _slip_force_calc(wheel_data: RuntimeData.Wheels, wheel_index: int, values: Resource):
	
	var sx = values.brush_Csx * wheel_data.slip_ratio[wheel_index]
	var sy = values.brush_Csy * tan(wheel_data.slip_angle[wheel_index])

	wheel_data.slip_force_x[wheel_index] = sx
	wheel_data.slip_force_y[wheel_index] = sy
	wheel_data.s_combined[wheel_index] = sqrt(sx * sx + sy * sy)


## Calculates the total tire force with the brush model's friction limit.
##
## When the friction limit is almost zero (below 0.001 N, for example when the
## wheel has no load) [code]theta[/code] is set to 0.0 and so no force is produced.
##
## The result is the size of the combined force, in newtons. It has no direction
## yet. [method force_split_calc] provides that.
func _total_force_calc(wheel_data: RuntimeData.Wheels, wheel_index: int, values: Resource):
	
	wheel_data.friction_limit[wheel_index] = values.brush_mu * wheel_data.normal_load[wheel_index]
	var mu_Fz = wheel_data.friction_limit[wheel_index]
	if mu_Fz > 0.001:
		wheel_data.theta[wheel_index] = wheel_data.s_combined[wheel_index] / (3.0 * mu_Fz)
	else:
		wheel_data.theta[wheel_index] = 0.0

	var theta = wheel_data.theta[wheel_index]

	if theta <= 1.0:
		wheel_data.total_force[wheel_index] = mu_Fz * (3.0 * theta - 3.0 * theta * theta + theta * theta * theta)
	else:
		wheel_data.total_force[wheel_index] = mu_Fz


## Splits the total tire force into a longitudinal and a lateral part.
##
## Results are stored in [code]longitude_force[i][/code] and
## [code]lateral_force[i][/code] in newtons. Both are set to 0.0 when
## [code]s_combined[/code] is almost zero (below 0.0001), to avoid dividing by zero.
func _force_split_calc(wheel_data: RuntimeData.Wheels, wheel_index: int):
	var s_combined = wheel_data.s_combined[wheel_index]

	if s_combined > 0.0001:
		var F_total = wheel_data.total_force[wheel_index]
		wheel_data.longitude_force[wheel_index] = F_total * (wheel_data.slip_force_x[wheel_index] / s_combined)
		wheel_data.lateral_force[wheel_index] = F_total * (wheel_data.slip_force_y[wheel_index] / s_combined)
	else:
		wheel_data.longitude_force[wheel_index] = 0.0
		wheel_data.lateral_force[wheel_index] = 0.0


## Turns the force values into world-space vectors and applies them to the car.
##
## The combined force is applied to [param car] with
## [method RigidBody3D.apply_force] at the ground contact point, using the
## contact point's offset from the car's origin.
func _force_vector_calc(wheel: RayCast3D, wheel_data: RuntimeData.Wheels, wheel_index: int, car: RigidBody3D):
	wheel_data.longitude_force_vector[wheel_index] = wheel_data.longitude_force[wheel_index] * -wheel.global_transform.basis.z
	wheel_data.lateral_force_vector[wheel_index] = wheel_data.lateral_force[wheel_index] * wheel.global_transform.basis.x
	wheel_data.combined_force_vector[wheel_index] = wheel_data.longitude_force_vector[wheel_index] + wheel_data.lateral_force_vector[wheel_index]

	var force_pos = wheel.get_collision_point() - car.global_position
	car.apply_force(wheel_data.combined_force_vector[wheel_index], force_pos)
	

## Updates the spin speed of one wheel.
##
## Call this once per physics frame for each wheel, after the engine, brake and
## tire force scripts have run, because it reads their results.
##
## [b]In the air[/b] (not colliding): the net torque is the engine torque minus the
## brake torque. The brake torque always opposes the current spin direction (it
## uses the sign of the angular velocity, so it does nothing when the wheel is
## stopped). A drag torque that grows with the spin speed
## ([code]0.001 * |ω|[/code], hard coded) slows the wheel. The speed is
## integrated implicitly,
## [code]ω = (ω + τ/I · dt) / (1 + drag/I · dt)[/code], which stays stable.[br]
## [b]On the ground[/b] (colliding): the net torque is the engine torque minus the
## brake torque, minus the reaction to the tire's longitudinal force
## ([code]longitude_force * wheel_radius[/code]), minus rolling resistance
## ([code]rolling_resistance_coeff * normal_force * wheel_radius[/code], opposing
## the spin). The angular velocity changes by [code]net_torque / wheel_inertia * delta[/code].
##
## On the ground, when the brake is applied and the wheel has been driven below
## zero speed, the angular velocity is set to 0.0. So the brakes can stop the
## wheel but never make it spin backward.
##
## [param wheel] is the wheel's raycast.[br]
## [param delta] is the time step in seconds.[br]
## [param wheel_data] is the runtime wheel state ([code]wheel_angular_velocity[/code]
## is updated).[br]
## [param engine_data] provides [code]wheel_engine_torque[/code].[br]
## [param brake_data] provides [code]wheel_brake_torque[/code].[br]
## [param suspension_data] provides [code]wheel_spring_force[/code] for the rolling
## resistance.[br]
## [param values] is the car tuning resource.
func get_wheel_angular_velocity(car: RigidBody3D, wheel: RayCast3D, delta: float, wheel_data: RuntimeData.Wheels, engine_data: RuntimeData.Motor, brake_data: RuntimeData.Brake, suspension_data: RuntimeData.Suspension, values: Resource):
	var wheel_index: int = wheel.get_meta("wheel_index")
	var net_torque: float

	# in air behavior

	if not wheel.is_colliding():

		var brake_torque = brake_data.wheel_brake_torque[wheel_index] * signf(wheel_data.wheel_angular_velocity[wheel_index]) if signf(wheel_data.wheel_angular_velocity[wheel_index]) != 0.0 else brake_data.wheel_brake_torque[wheel_index] 
		var air_drag_coeff = 0.001 * absf(wheel_data.wheel_angular_velocity[wheel_index])

		net_torque = engine_data.wheel_engine_torque[wheel_index] - brake_torque
		wheel_data.wheel_angular_velocity[wheel_index] = (wheel_data.wheel_angular_velocity[wheel_index] + (net_torque / values.wheel_inertia) * delta) / (1.0 + (air_drag_coeff / values.wheel_inertia) * delta)

	# on ground behavior

	else:
		var normal_force = suspension_data.wheel_spring_force[wheel_index].length()
		var rolling_resistance = values.rolling_resistance_coeff * normal_force * values.wheel_radius * signf(wheel_data.wheel_angular_velocity[wheel_index])
		var ground_reaction_torque = wheel_data.longitude_force[wheel_index] * values.wheel_radius
	
		net_torque = engine_data.wheel_engine_torque[wheel_index] - brake_data.wheel_brake_torque[wheel_index] - ground_reaction_torque - rolling_resistance
		wheel_data.wheel_angular_velocity[wheel_index] += (net_torque / values.wheel_inertia) * delta
		
		var meshes = [car.fl_wheel_mesh, car.fr_wheel_mesh, car.rr_wheel_mesh, car.rl_wheel_mesh]
		if meshes[wheel_index].get_child(0) != null:
			meshes[wheel_index].get_child(0).rotation.x -= wheel_data.wheel_angular_velocity[wheel_index] * delta
		else:
			push_error("No mesh at: ", wheel_index)

		if brake_data.wheel_brake_torque[wheel_index] > 0.0 and wheel_data.wheel_angular_velocity[wheel_index] < 0.0:
			wheel_data.wheel_angular_velocity[wheel_index] = 0.0 # to prevent signf from failing
