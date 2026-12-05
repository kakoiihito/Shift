## Raycast suspension for a four wheel car. Contains raw, damper, and antirollbar forces.
##
## [b]Pipeline for one wheel (see [method suspension_proccess]):[/b][br]
## 1. Work out the mass this wheel carries (sprung mass).[br]
## 2. Derive the spring rate from the sprung mass and the ride frequency.[br]
## 3. Compute the damper force from the vertical velocity at the contact point.[br]
## 4. Compute the anti-roll bar force from the left/right compression
## difference.[br]
## 5. Compute the spring compression from the ray hit.[br]
## 6. Sum the forces, apply them to the car and position the wheel mesh.
##
## [b]Requirements:[/b][br]
## - Each [RayCast3D] must have a [code]"wheel_index"[/code] meta value (0 =
## front left, 1 = front right, 2 = rear left, 3 = rear right).[br]
## - The ray's [code]target_position[/code] length is the suspension's fully
## extended (rest) length. Its local Y axis is the spring's up direction.[br]
## - The [code]car[/code] body must provide the wheel mesh nodes
## [code]fl_wheel_mesh[/code], [code]fr_wheel_mesh[/code],
## [code]rl_wheel_mesh[/code] and [code]rr_wheel_mesh[/code].[br]
## - The suspension runtime data must provide [code]compression[/code] (one float
## per wheel) and [code]wheel_spring_force[/code] (one [Vector3] per wheel).
##
## [b]Units:[/b] meters, kilograms, seconds and newtons.
extends Node


## Runs one step of the suspension simulation for a single wheel.
##
## Call this once per physics frame for each wheel ray.
##
## [param ray] is the wheel's raycast.[br]
## [param data] is the runtime suspension state (read and written).[br]
## [param car] is the car body that the forces act on.[br]
## [param values] is the car tuning resource.
func suspension_proccess(ray: RayCast3D, data: RuntimeData.Suspension, car: RigidBody3D, values: Resource):
	var wheel_index: int = ray.get_meta("wheel_index")
	if ray.is_colliding():
		var sprung_mass = _sprung_mass_calc(car, values, wheel_index)
		var k = _spring_rate_calc(car, values, wheel_index)
		var spring_dampning = _spring_dampning_calc(ray, car, values, k, sprung_mass, wheel_index)
		var arb_force = _anti_roll_bar_calc(data, values)
		data.compression[wheel_index] = _compression_calc(ray, data, values, wheel_index)
		
		_spring_force_calc(ray, data, car, k, spring_dampning, arb_force, wheel_index)
	else:
		var wheels = [car.fl_wheel_mesh, car.fr_wheel_mesh, car.rl_wheel_mesh, car.rr_wheel_mesh]
		data.compression[wheel_index] = 0.0
		var rest_length = ray.target_position.length()
		wheels[wheel_index].position.y = -rest_length


## Calculates the anti-roll bar force for each wheel.
##
## Returns an array of four forces in newtons, in the order front left, front
## right, rear left, rear right. The caller adds the value for each wheel to its
## spring force.
func _anti_roll_bar_calc(data: RuntimeData.Suspension, values: Resource):# anti roll bar calc
		
	var arb_force: Array[float] = [0.0, 0.0, 0.0, 0.0]
		
	if values.front_antiroll_bar:
		var arb = values.front_antiroll_bar_stiffness * (data.compression[0] - data.compression[1])
		arb_force[0] = -arb
		arb_force[1] = arb

	if values.rear_antiroll_bar:
		var arb = values.rear_antiroll_bar_stiffness * (data.compression[2] - data.compression[3])
		arb_force[2] = -arb
		arb_force[3] = arb
	
	return arb_force
		

## Calculates the part of the car's mass that one wheel's spring carries.
##
## [param i] is the wheel index (0 = front left, 1 = front right, 2 = rear left,
## 3 = rear right).

## Returns the sprung mass in kg.
func _sprung_mass_calc(car: RigidBody3D, values: Resource, i: int):
	
	var sprung_mass = 0.0

	sprung_mass = car.mass * values.weight_distribution[i]
	return sprung_mass
		

## Calculates the spring rate (stiffness) of one wheel from its ride frequency.
##
## [param i] is the wheel index.
##
## Returns the spring rate in N/m.
func _spring_rate_calc(car: RigidBody3D, values: Resource, i: int):
	# frequency based spring rate calc
	var sprung_mass = 0.0
	var omega_n = 0.0

	sprung_mass = car.mass * values.weight_distribution[i]
	omega_n = TAU * values.ride_frequency[i]
	
	var k = sprung_mass * omega_n * omega_n
	return k 


## Calculates the damper force of one wheel.
##
## [param k] is the spring rate from [method spring_rate_calc].[br]
## [param sprung_mass] is the mass from [method sprung_mass_calc].[br]
## [param i] is the wheel index.
##
## Returns the damper force in newtons. The caller subtracts it from the spring
## force.
func _spring_dampning_calc(ray: RayCast3D,car: RigidBody3D, values: Resource, k: float, sprung_mass: float, i: int):
	
	var hit = ray.get_collision_point()
	var up_dir_spring = ray.global_transform.basis.y
	
	var world_vel = _get_point_velocity(hit, car)
	var relative_vel = up_dir_spring.dot(world_vel)
	var c_crit = 2.0 * sqrt(k * sprung_mass)
	var c: float

	c = (values.damper_ratio[i] if relative_vel > 0.0 else values.damper_ratio[i]) * c_crit
	var spring_dampning = c * pow(abs(relative_vel), values.velocity_exponent) * sign(relative_vel)
	return spring_dampning
	

## Combines the spring, damper and anti-roll forces, applies them to the car and
## moves the wheel mesh.
##
## The wheel mesh is placed at the ground contact point, along the spring
## direction from the ray's origin.
##
## [param k] is the spring rate from [method spring_rate_calc].[br]
## [param spring_dampning] is the damper force from
## [method spring_dampning_calc].[br]
## [param arb_force] is the array from [method anti_roll_bar_calc].[br]
## [param i] is the wheel index.
func _spring_force_calc(ray: RayCast3D, data: RuntimeData.Suspension, car: RigidBody3D, k: float, spring_dampning: float, arb_force: Array[float], i: int):
		
		var wheels = [car.fl_wheel_mesh, car.fr_wheel_mesh, car.rl_wheel_mesh, car.rr_wheel_mesh]
		var hit = ray.get_collision_point()
		var up_dir_spring = ray.global_transform.basis.y
		var hit_distance = ray.global_position.distance_to(hit)

		var spring_force = k * data.compression[i]
		data.wheel_spring_force[i] = (spring_force - spring_dampning + arb_force[i]) * up_dir_spring
		
		wheels[i].global_position = ray.global_position - up_dir_spring * hit_distance
		var wheel_force_area = ray.global_position - car.global_position
		car.apply_force(data.wheel_spring_force[i], wheel_force_area)

		# compression calc

## Calculates how far the spring of one wheel is compressed and stores it in
## [code]data.compression[i][/code].
##
## [param i] is the wheel index.
func _compression_calc(ray: RayCast3D, data: RuntimeData.Suspension, values: Resource, i: int):
	
	var hit = ray.get_collision_point()
	var hit_distance = ray.global_position.distance_to(hit)
	var rest_length = ray.target_position.length()
	return clamp(rest_length - hit_distance, 0, values.max_compression[i]) 


## Returns the velocity of the car body at a point in world space.
##
## [param point] is the world-space position to evaluate.[br]
## [param car] is the rigid body.
##
## Returns the world-space velocity in m/s.
func _get_point_velocity(point: Vector3, car: RigidBody3D) -> Vector3:
	return car.linear_velocity + car.angular_velocity.cross(point - car.global_position)
