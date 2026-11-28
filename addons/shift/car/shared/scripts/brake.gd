## Brake pedal smoothing and brake torque calculation.
##
## [b]Pipeline (see [method brake_process]):[/b][br]
## 1. Smooth the brake pedal input.[br]
## 2. Count the wheels that have brakes.[br]
## 3. Split the brake torque between those wheels, skipping wheels where the ABS
## is active.
##
## [b]Input actions used:[/b] [code]"Brake"[/code] (pedal, 0..1).
##
## [b]Wheel index order[/b] used by the per-wheel arrays: 0 = front left, 1 =
## front right, 2 = rear left, 3 = rear right.
##
## [b]Runtime data fields used:[/b] [code]input_brake[/code],
## [code]active_wheels_brake[/code], [code]brake_torque[/code],
## [code]wheel_brake_torque[/code] (one float per wheel) and
## [code]abs_active[/code] (one bool per wheel, set by the ABS logic elsewhere).
##
## [b]Units:[/b] torque in N·m.
extends Node


## Runs one step of the brake simulation.
##
## Call this once per physics frame.
##
## [param delta] is the time step in seconds.[br]
## [param Data] is the runtime brake state (read and written).[br]
## [param Values] is the car tuning resource.
func brake_process(delta: float, BrakeData: RuntimeData.Brake, AssistsData: RuntimeData.Assists, Values: Resource, brake_input: float) -> void:
	
	BrakeData.input_brake = brake_input
	
	_active_brake_wheels_calc(BrakeData, Values)
	_brake_torque_calc(BrakeData, AssistsData, Values)

## Counts how many wheels have brakes and stores the result in
## [code]Data.active_wheels_brake[/code].
func _active_brake_wheels_calc(BrakeData: RuntimeData.Brake, Values: Resource):
	
	var brake_wheels = [Values.fl_torque_brake, Values.fr_torque_brake, Values.rl_torque_brake, Values.rr_torque_brake]
	
	BrakeData.active_wheels_brake = 0
	for i in range(4):
		if brake_wheels[i]:
			BrakeData.active_wheels_brake += 1
	
	if BrakeData.active_wheels_brake == 0:
		pass


## Calculates the brake torque for each wheel and stores it in
## [code]Data.wheel_brake_torque[/code].
func _brake_torque_calc(BrakeData: RuntimeData.Brake, AssistsData: RuntimeData.Assists, Values: Resource):
	
	var brake_wheels = [Values.fl_torque_brake, Values.fr_torque_brake, Values.rl_torque_brake, Values.rr_torque_brake]
	
	if BrakeData.input_brake <= 0.0:
		for i in range(4):
			BrakeData.wheel_brake_torque[i] = 0.0
		return
		
	for i in range(4):
		if AssistsData.abs_active[i] != true:
			BrakeData.brake_torque = (BrakeData.input_brake * Values.max_brake_torque) / BrakeData.active_wheels_brake
		elif AssistsData.abs_active[i] == true:
			
			BrakeData.brake_torque = (maxf(AssistsData.abs_input_brake[i], AssistsData.tc_input_brake[i]) * Values.max_brake_torque) / BrakeData.active_wheels_brake
			
	for i in range(4):
		if brake_wheels[i]:
			BrakeData.wheel_brake_torque[i] = BrakeData.brake_torque
