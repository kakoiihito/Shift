## Manual transmission gear and gear ratio selection.
##
## [b]Input actions used:[/b] [code]"Clutch"[/code] (pedal, 0..1, where 1 is
## fully pressed), [code]"ShiftUp"[/code] and [code]"ShiftDown"[/code].
##
## [b]Runtime data fields used:[/b] [code]current_gear[/code],
## [code]current_gear_ratio[/code], [code]is_shifting[/code] and
## [code]shift_timer[/code]. Other scripts, such as the clutch and drivetrain
## calculation, read these to know whether the car is in gear.
extends Node


## Runs one step of the transmission simulation.
##
## Call this once per physics frame.
##
## [param delta] is the time step in seconds.[br]
## [param data] is the runtime transmission state (read and written).[br]
## [param values] is the car tuning resource that holds the
## [code]gear_ratio[/code] array.
func transmission_process(delta: float, data: RuntimeData.Transmission, values: Resource, shift_up_input: bool, shift_down_input: bool, clutch_iput: float):
	
	gear_change(data, values, shift_up_input, shift_down_input, clutch_iput)
	gear_ratio_change(data, delta, values)
	

## Handles shift up and shift down requests.
##
## The gear number changes immediately, but the gear ratio is only applied when
## the shift finishes (see [method gear_ratio_change]).
func gear_change(data: RuntimeData.Transmission, values: Resource, shift_up_input: bool, shift_down_input: bool, clutch_iput: float):
	
	var target_clutch = clutch_iput
	if not data.is_shifting and target_clutch > 0.95:
		if shift_up_input and data.current_gear < values.gear_ratio.size() - 1:
			data.current_gear += 1
			data.is_shifting = true
			data.shift_timer = values.time_per_shift
		elif shift_down_input and data.current_gear > 0:
			data.current_gear -= 1
			data.is_shifting = true
			data.shift_timer = values.time_per_shift


## Updates the active gear ratio and finishes shifts that are in progress.
##
## [param delta] is the time step in seconds.
func gear_ratio_change(data: RuntimeData.Transmission, delta: float, values: Resource):

	if data.is_shifting:
		data.current_gear_ratio = 0.0
		data.shift_timer -= delta
		if data.shift_timer <= 0.0:
			data.current_gear_ratio = values.gear_ratio[data.current_gear]
			data.is_shifting = false
