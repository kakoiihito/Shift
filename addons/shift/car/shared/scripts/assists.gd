## Traction control and ABS system management and calculation.
##
## [b]Pipeline (see [method abs_proccess]):[/b][br]
## 1. Group the wheels into ABS channels based on the current ABS mode.[br]
## 2. Take the worst slip ratio of each channel and decide if ABS is active.[br]
## 3. Move each wheel's brake input toward the target (driver pedal, reduced while active).
##
## [b]Pipeline (see [method tc_proccess]):[/b][br]
## 1. Traction control engine torque management ([method _tc_engine_step]).[br]
## 2. Traction control braking management ([method _tc_brake_step]).[br]
## 3. Scale each wheel's engine torque by its [code]tc_factor[/code].
##
## [b]Input actions used:[/b] [code]"Brake"[/code] (pedal, 0..1).
##
## [b]Runtime data fields used:[/b] [code]brake_data.input_brake[/code],
## [code]wheel_data.slip_ratio[/code], [code]EngineData.wheel_engine_torque[/code],
## and the per-wheel [code]abs_*[/code] and [code]tc_*[/code] fields of the assists data.
##
## [b]Units:[/b] slip ratio is dimensionless, brake inputs are 0..1, rates are
## change per second, torque in N·m, [code]delta[/code] in seconds.
extends Node

## Runs one ABS step.
##
## Call this once per physics frame. It updates [param assists_data] in place:
## [code]abs_active[/code] and [code]abs_input_brake[/code].
##
## [param delta] is the time step in seconds.[br]
## [param assists_data] is the runtime assists state (read and written).[br]
## [param brake_data] is the runtime brake state (driver pedal input).[br]
## [param wheel_data] is the runtime wheel state (slip ratios).[br]
## [param values] is the vehicle tuning resource (ABS mode, thresholds, rates).
func abs_proccess(delta: float, assists_data: RuntimeData.Assists, brake_data: RuntimeData.Brake, wheel_data: RuntimeData.Wheels, values: Resource) -> void:
	
	var channel_type: Array = []
	
	if values.current_abs_mode == values.AbsType.ONE_CHANNEL:
		channel_type = [[0, 1], [2, 3]]
	if values.current_abs_mode == values.AbsType.TWO_CHANNEL:
		channel_type = [[0, 1, 2, 3]]
	if values.current_abs_mode == values.AbsType.THREE_CHANNEL:
		channel_type = [[0], [1], [2, 3]]
	if values.current_abs_mode == values.AbsType.FOUR_CHANNEL:
		channel_type = [[0], [1], [2], [3]]
		
	for i in range(4):
		if not values.abs:
			assists_data.abs_active[i] = false
			assists_data.abs_input_brake[i] = brake_data.input_brake
			continue

	for channel in channel_type:

		var slip = -INF
		for w in channel:
			slip = maxf(slip, wheel_data.slip_ratio[w])

		var active = assists_data.abs_active[channel[0]]
		if active:
			if slip < values.abs_slip_apply:      # channel has recovered
				active = false
		elif slip > values.abs_slip_release:      # channel slipping too much
			active = true

		var target = brake_data.input_brake
		if active:
			target *= values.abs_pedal_target

		for w in channel:
			assists_data.abs_active[w] = active

			var current = assists_data.abs_input_brake[w]
			var rate = values.abs_rate_release if target < current else values.abs_rate_apply
			assists_data.abs_input_brake[w] = move_toward(current, target, rate * delta)

## Runs one traction control step.
##
## Call this once per physics frame. It updates [param assists_data] in place
## ([code]tc_active[/code], [code]tc_factor[/code], [code]tc_input_brake[/code])
## and scales [code]EngineData.wheel_engine_torque[/code] by [code]tc_factor[/code].
##
## [param delta] is the time step in seconds.[br]
## [param assists_data] is the runtime assists state (read and written).[br]
## [param brake_data] is the runtime brake state (driver pedal input).[br]
## [param EngineData] is the runtime engine state ([code]wheel_engine_torque[/code] is read and scaled).[br]
## [param wheel_data] is the runtime wheel state (slip ratios).[br]
## [param values] is the vehicle tuning resource (TC type, thresholds, rates).
func tc_proccess(delta: float, assists_data: RuntimeData.Assists, brake_data: RuntimeData.Brake, EngineData: RuntimeData.Motor, wheel_data: RuntimeData.Wheels, values: Resource) -> void:

	if not values.tc:
		for i in range(4):
			assists_data.tc_active[i] = false
			assists_data.tc_factor[i] = 1.0
			assists_data.tc_input_brake[i] = 0.0
		return

	if values.current_tc_type == values.TcType.TORQUE_VECTORING:

		for i in range(4):
			var slip = wheel_data.slip_ratio[i]
			_tc_engine_step(i, slip, delta, assists_data, values)
			_tc_brake_step(i, delta, assists_data, brake_data, EngineData, values)
			
			EngineData.wheel_engine_torque[i] *= assists_data.tc_factor[i]

	if values.current_tc_type == values.TcType.WORST_SLIP:

		var worst = -1.0
		for i in range(4):
			if absf(EngineData.wheel_engine_torque[i]) > 0.0:
				worst = maxf(worst, wheel_data.slip_ratio[i])

		_tc_engine_step(0, worst, delta, assists_data, values)

		for i in range(4):
			assists_data.tc_active[i] = assists_data.tc_active[0]
			assists_data.tc_factor[i] = assists_data.tc_factor[0]
			EngineData.wheel_engine_torque[i] *= assists_data.tc_factor[i]

## Decides whether TC is active for the given wheel and ramps its engine torque
func _tc_engine_step(i: int, slip: float, delta: float, assists_data: RuntimeData.Assists, values: Resource) -> void:
	if assists_data.tc_active[i]:
		if slip < values.tc_slip_apply:      # recovered
			assists_data.tc_active[i] = false
	elif slip > values.tc_slip_release:         # spinning too much
		assists_data.tc_active[i] = true
		
	if values.tc_use_engine_cut == true:
		var target = values.tc_torque_factor if assists_data.tc_active[i] else 1.0
		var current = assists_data.tc_factor[i]
		var rate = values.tc_rate_release if target < current else values.tc_rate_apply
		assists_data.tc_factor[i] = move_toward(current, target, rate * delta)
	else:
		assists_data.tc_factor[i] = 1.0

## Ramps the TC brake input of the given wheel toward [code]tc_brake_pedal_target[/code].
func _tc_brake_step(i: int, delta: float, assists_data: RuntimeData.Assists, brake_data: RuntimeData.Brake, EngineData: RuntimeData.Motor, values: Resource) -> void:
	var driven = absf(EngineData.wheel_engine_torque[i]) > 0.0

	var target: float = 0.0
	if values.tc_use_brakes and assists_data.tc_active[i] and driven and brake_data.input_brake < 0.05:
		target = values.tc_brake_pedal_target

	var current= assists_data.tc_input_brake[i]
	var rate = values.tc_brake_rate_apply if target > current else values.tc_brake_rate_release
	assists_data.tc_input_brake[i] = move_toward(current, target, rate * delta)
	
