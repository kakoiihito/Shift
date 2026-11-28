## Engine, clutch and drivetrain torque simulation for a vehicle.
##
## [b]Pipeline (see [method motor_process]):[/b][br]
## 1. Count how many wheels receive engine torque.[br]
## 2. Compute the torque the engine produces from the throttle and torque curve.[br]
## 3. Compute internal engine friction.[br]
## 4. Compute the torque transferred through the clutch.[br]
## 5. Integrate engine angular velocity and derive RPM.[br]
## 6. Convert clutch torque to wheel torque and split it between wheels
## (center split for AWD, then open / Torsen / clutch-type LSD per axle).
##
## [b]Units:[/b] torque in N·m, angular velocity in rad/s, inertia in kg·m²,
## RPM in revolutions per minute, [code]delta[/code] in seconds.
##
## [b]Input actions used:[/b] [code]"Gas"[/code] (throttle, 0..1) and
## [code]"Clutch"[/code] (clutch pedal, 0..1, where 1 is fully pressed/disengaged).
extends Node


## Runs one simulation step of the whole engine and drivetrain model.
##
## Call this once per physics frame. It updates [param engine_data] in place:
## [code]engine_driven_count[/code], [code]engine_torque[/code],
## [code]clutch_torque_on_engine[/code], [code]engine_angular_velocity[/code],
## [code]engine_rpm[/code] and [code]wheel_engine_torque[/code].
## [param transmission_data] and [param wheel_data] are only read.
##
## [param delta] is the time step in seconds.[br]
## [param engine_data] is the runtime engine state (read and written).[br]
## [param transmission_data] is the runtime gearbox state (current gear, gear
## ratio, shifting flag).[br]
## [param wheel_data] is the runtime wheel state (angular velocities and slip
## ratios).[br]
## [param values] is the vehicle tuning resource (torque curve, inertias,
## final drive, differential type and so on).
##
func motor_process(delta: float, engine_data: RuntimeData.Motor, transmission_data: RuntimeData.Transmission, wheel_data: RuntimeData.Wheels, values: Resource, throttle_input: float, clutch_input: float) -> void:
	
	# driven count calc
	
	_driven_count_calc(values, engine_data)
	
	# engine torque calculation
	
	_engine_torque_calc(engine_data, values, throttle_input)
	
	# engine friciton calculation
	
	_engine_friction_calc(engine_data, values)
	
	# clutch torque calculation
		
	_clutch_torque_calc(transmission_data, wheel_data, engine_data, values, delta, clutch_input)
			
	# engine rpm calculation

	_engine_rpm_calc(engine_data, values, delta, throttle_input)
	
	# engine stalling
	
	# removed for the time being
	
	#Torque division (lsds, open diff)
	
	_wheel_torque_divison(transmission_data, engine_data, wheel_data, values)
	

## Counts how many wheels are driven by the engine and stores the result in
## [code]engine_data.engine_driven_count[/code].
func _driven_count_calc(values: Resource, engine_data: RuntimeData.Motor):
	
	var driven_wheels = [values.fl_torque_engine, values.fr_torque_engine, values.rl_torque_engine, values.rr_torque_engine]
	var driven_count = 0

	for i in range(4):
		if driven_wheels[i]:
			driven_count += 1

	engine_data.engine_driven_count = driven_count


## Sums the angular velocities of all driven wheels.
## Returns the sum of driven wheel angular velocities in rad/s.
func _angular_velocity_sum_calc(wheel_data: RuntimeData.Wheels, values: Resource):
	
	var driven_wheels = [values.fl_torque_engine, values.fr_torque_engine, values.rl_torque_engine, values.rr_torque_engine]

	var angular_velocity_sum: float = 0.0
	
	for i in range(4):
		if driven_wheels[i]:
			angular_velocity_sum += wheel_data.wheel_angular_velocity[i]

	
	return angular_velocity_sum
	

## Calculates the torque the engine produces this frame and stores it in
## [code]engine_data.engine_torque[/code].
func _engine_torque_calc(engine_data: RuntimeData.Motor, values: Resource, throttle_input: float):
	

	var normalized_rpm = engine_data.engine_rpm / values.max_rpm

	engine_data.engine_torque = values.torque_curve.sample(normalized_rpm) * values.max_torque * throttle_input
	

## Calculates the internal friction torque of the engine at its current RPM.
## Returns the friction torque in N·m.
func _engine_friction_calc(engine_data: RuntimeData.Motor, values: Resource):
	
	
	var normalized_rpm = engine_data.engine_rpm / values.max_rpm
	var base_friction = values.friction_c0                      
	var linear_friction = values.friction_c1 * normalized_rpm       
	var quadratic_friction = values.friction_c2 * normalized_rpm * normalized_rpm
	return base_friction + linear_friction + quadratic_friction
	
	
## Calculates the torque the clutch transfers between engine and drivetrain and
## stores it in [code]engine_data.clutch_torque_on_engine[/code].
## The reported torque is positive when the clutch is slowing the engine down
## (engine faster than the driveline).
##
## The clutch torque is set to zero, and no calculation is done, when:[br]
## - the gearbox is shifting,[br]
## - the current gear is [code]1[/code] (treated as neutral by this code),[br]
## - the total drivetrain ratio is effectively zero,[br]
## - no wheels are driven.
func _clutch_torque_calc(transmission_data: RuntimeData.Transmission, wheel_data: RuntimeData.Wheels, engine_data: RuntimeData.Motor, values: Resource, delta: float, clutch_input: float):

	if transmission_data.is_shifting or transmission_data.current_gear == 1:
		engine_data.clutch_torque_on_engine = 0.0
		return

	var drivetrain_ratio = transmission_data.current_gear_ratio * values.final_drive
	if abs(drivetrain_ratio) < 0.0001:
		engine_data.clutch_torque_on_engine = 0.0
		return

	if engine_data.engine_driven_count <= 0:
		engine_data.clutch_torque_on_engine = 0.0
		return
	
	var current_clutch = 1.0 - clutch_input
	
	var max_transferable_torque = values.max_clutch_torque * current_clutch

	var angular_velocity_sum = _angular_velocity_sum_calc(wheel_data, values)
	var clutch_ang_vel = (angular_velocity_sum / engine_data.engine_driven_count) * drivetrain_ratio
	
	var reflected_inertia = (values.wheel_inertia / (drivetrain_ratio * drivetrain_ratio)) * engine_data.engine_driven_count
	var combined_inertia = values.engine_inertia + reflected_inertia
	var total_angular_momentum = (engine_data.engine_angular_velocity * values.engine_inertia) + (clutch_ang_vel * reflected_inertia)
	var full_lock_ang_vel = total_angular_momentum / combined_inertia
	var required_torque = (values.engine_inertia * (engine_data.engine_angular_velocity - full_lock_ang_vel)) / delta
	var clutch_torque = clampf(required_torque, -1 * max_transferable_torque, max_transferable_torque)
	
	engine_data.clutch_torque_on_engine = clutch_torque


## Integrates the engine's angular velocity and updates its RPM.
##
## Behavior details:[br]
## - At or above [code]max_rpm[/code] the engine's own torque is cut (rev
## limiter), leaving only the clutch torque.[br]
## - Negative angular velocity is clamped to zero, so the engine never spins
## backwards.[br]
## - [code]engine_data.engine_rpm[/code] is derived from the new angular velocity
## with [code]rpm = ω * 60 / TAU[/code].
func _engine_rpm_calc(engine_data: RuntimeData.Motor, values: Resource, delta: float, throttle_input: float):
	
	var engine_friction = _engine_friction_calc(engine_data, values)
	
	var net_engine_torque = engine_data.engine_torque - ((1.0 - throttle_input) * engine_friction) - (engine_data.clutch_torque_on_engine)
	
	if engine_data.engine_angular_velocity >= values.max_rpm * TAU / 60.0:
		net_engine_torque = -engine_data.clutch_torque_on_engine - 1.0 # subtract by 1.0 to bypass max rpm bug
		
	if engine_data.engine_angular_velocity < 0.0:
		engine_data.engine_angular_velocity = 0.0
	
	var engine_angular_accel = net_engine_torque / values.engine_inertia
	engine_data.engine_angular_velocity += engine_angular_accel * delta
	
	engine_data.engine_rpm = engine_data.engine_angular_velocity * 60.0 / TAU
		
## Calculates the final torque at the wheel and divides it across the drive train.
## Has custom wheel drive, open differential and multiple LSD behaviors.
func _wheel_torque_divison(transmission_data: RuntimeData.Transmission, engine_data: RuntimeData.Motor, wheel_data: RuntimeData.Wheels, values: Resource):
	var driven_wheels = [values.fl_torque_engine, values.fr_torque_engine, values.rl_torque_engine, values.rr_torque_engine]
	var drivetrain_ratio = transmission_data.current_gear_ratio * values.final_drive

	var torque_at_wheels = engine_data.clutch_torque_on_engine * drivetrain_ratio * values.drive_train_efficeny

	# finding axle usage (refuses abnormal configurations, more info in values.gd)

	var front_driven = values.fl_torque_engine and values.fr_torque_engine
	var rear_driven = values.rl_torque_engine and values.rr_torque_engine

	var do_front = false
	var do_rear = false

	if front_driven and rear_driven:
		do_front = true
		do_rear = true
	elif front_driven:
		do_front = true
	elif rear_driven:
		do_rear = true
	else:
		var per_wheel_torque = torque_at_wheels / engine_data.engine_driven_count if engine_data.engine_driven_count > 0 else 0.0
		for i in range(4):
			engine_data.wheel_engine_torque[i] = per_wheel_torque if driven_wheels[i] else 0.0

	var both_driven = do_front and do_rear

	for axle_index in range(2):
		var active = do_front if axle_index == 0 else do_rear
		if not active:
			continue

		var idx_a = 0 if axle_index == 0 else 2
		var idx_b = 1 if axle_index == 0 else 3

		# awd behavior

		var axle_torque: float
		if both_driven:
			axle_torque = torque_at_wheels * values.center_diff_split if axle_index == 0 else torque_at_wheels * (1.0 - values.center_diff_split)
		else:
			axle_torque = torque_at_wheels

		# variable definitions

		var slip_a = wheel_data.slip_ratio[idx_a]
		var slip_b = wheel_data.slip_ratio[idx_b]

		var T_lock: float
		var T_high: float
		var T_low: float

		# type of lsd or open diff

		if values.differential == values.DifferentialType.TORSEN_LSD:
			if min(slip_a, slip_b) <= 0.0:
				T_high = axle_torque / 2.0
				T_low  = axle_torque / 2.0
			else:
				T_high = axle_torque * (values.TBR / (values.TBR + 1.0))
				T_low  = axle_torque * (1.0 / (values.TBR + 1.0))
		elif values.differential == values.DifferentialType.CLUTCH_LSD:
			var sign_val: float = 1.0 if axle_torque >= 0.0 else -1.0
			var abs_axle: float = abs(axle_torque)
			T_lock = values.minimum_clutch_lsd_force + (abs_axle * values.clutch_lsd_ramp_factor)
			T_lock = min(T_lock, abs_axle / 2.0)
			T_high = sign_val * ((abs_axle / 2.0) + T_lock)
			T_low  = sign_val * max((abs_axle / 2.0) - T_lock, 0.0)
		elif values.differential == values.DifferentialType.ELECTRONIC_LSD:
			pass # will write logic
		elif values.differential == values.DifferentialType.OPEN:
			T_high = axle_torque / 2.0
			T_low  = axle_torque / 2.0

		# actual torque division

		var diff = slip_a - slip_b
		if diff > values.SLIP_THRESHOLD:
			engine_data.wheel_engine_torque[idx_a] = T_low
			engine_data.wheel_engine_torque[idx_b] = T_high
		elif -diff > values.SLIP_THRESHOLD:
			engine_data.wheel_engine_torque[idx_a] = T_high
			engine_data.wheel_engine_torque[idx_b] = T_low
		else:
			engine_data.wheel_engine_torque[idx_a] = axle_torque / 2.0
			engine_data.wheel_engine_torque[idx_b] = axle_torque / 2.0
