## Engine, tire and collision audio for the car.
##
## [b]Pipeline (see [method sound_player_process]):[/b][br]
## 1. Position the engine player and set its pitch from the engine RPM.[br]
## 2. Position a tire player at each wheel and set its volume from how fast the
## tire is sliding.[br]
## 3. Play the collision sound when a new body is hit and speed is lost.
##
## [b]Units:[/b] speeds are in m/s, angular velocities in rad/s and volumes in
## decibels.
##
## [b]Requirements for the [code]car[/code] body:[/b]
## [code]contact_monitor[/code] must be enabled and
## [code]max_contacts_reported[/code] must be above 0, or collisions are never
## detected.
## Both are automatically enabled in the main car script (car.gd)
extends Node


## Runs one step of the car audio.
##
## Call this once per physics frame.
##
## [param sound_data] is the runtime audio state (read and written).[br]
## [param values] is the car tuning resource.[br]
## [param wheels] is the list of wheel raycasts. The engine sound is placed
## between the first two.[br]
## [param car] is the car body. Audio players are added as its children.[br]
## [param engine_data] is the runtime motor state.[br]
## [param wheel_data] is the runtime wheel state.
func sound_player_process(sound_data: RuntimeData.Sounds, values: CarValues, wheels: Array[RayCast3D], car: RigidBody3D, engine_data: RuntimeData.Motor, wheel_data: RuntimeData.Wheels):
	_engine_audio(sound_data, values, wheels, car, engine_data)
	_tire_audio(sound_data, values, wheels, car, wheel_data)
	_contact_audio(sound_data, values, car)


## Plays the collision sound on a new hit.
func _contact_audio(sound_data: RuntimeData.Sounds, values: CarValues, car: RigidBody3D):
	var speed = car.linear_velocity.length()
	var bodies = car.get_colliding_bodies()
	
	if values.main_collision_sound != null:
		_setup_players(sound_data.collision_players, car, values.main_collision_sound, [Vector3.ZERO])

		var new_hit = bodies.any(func(body): return body not in sound_data.previous_bodies) 
		var speed_lost = sound_data.previous_speed - speed

		if new_hit and speed_lost > 0.5:
			var db = linear_to_db(speed_lost)
			_update_players(sound_data.collision_players, [], [db], true)

		sound_data.previous_speed = speed
		sound_data.previous_bodies = bodies
	else:
		push_error("Assign Main Collision Sound in Values.")

## Sets the volume of each tire sound from how fast that tire is sliding.
func _tire_audio(sound_data: RuntimeData.Sounds, values: CarValues, wheels: Array[RayCast3D], car: RigidBody3D, wheel_data: RuntimeData.Wheels):

	var wheel_positions: Array[Vector3] = []
	var volumes_db: Array[float] = []
	wheel_positions.resize(wheels.size())
	volumes_db.resize(wheels.size())

	for i in range(wheels.size()):
		
		var offset = wheels[i].global_position - car.global_position
		var point_velocity = car.linear_velocity + car.angular_velocity.cross(offset)

		var forward_speed = point_velocity.dot(-wheels[i].global_basis.z)
		var side_velocity = point_velocity.dot(wheels[i].global_basis.x)
		var wheel_speed = wheel_data.wheel_angular_velocity[i] * values.wheel_radius

		var slide_speed = sqrt(pow(wheel_speed - forward_speed, 2) + pow(side_velocity, 2))

		var target = smoothstep(1.5, 30.0, slide_speed)

		if not wheels[i].is_colliding():
			target = 0.0

		wheel_positions[i] = car.to_local(wheels[i].global_position)
		volumes_db[i] = maxf(linear_to_db(target), -80.0)
	if values.main_tire_sound != null:
		_setup_players(sound_data.tire_players, car, values.main_tire_sound, wheel_positions, true)
		_update_players(sound_data.tire_players, [], volumes_db)
	else:
		push_error("Assign Main Tire Sound in Values.")

## Places the engine sound and sets its pitch from the engine RPM.
func _engine_audio(sound_data: RuntimeData.Sounds, values: CarValues, wheels: Array[RayCast3D], car: RigidBody3D, engine_data: RuntimeData.Motor) -> void:
	var axle_center = (wheels[0].global_position + wheels[1].global_position) * 0.5
	var engine_pos = car.to_local(axle_center)
	
	if values.main_engine_sound != null:
		_setup_players(sound_data.engine_players, car, values.main_engine_sound, [engine_pos], true)

		var t = clampf(inverse_lerp(values.idle_rpm, values.max_rpm, engine_data.engine_rpm), 0.0, 1.0)
		var rpm = lerpf(values.idle_rpm, values.max_rpm, t)
		var pitch = rpm / values.sound_reference_rpm

		_update_players(sound_data.engine_players, [pitch], [])
	else:
		push_error("Assign Main Engine Sound in Values.")

## Creates, positions and assigns streams to audio players.
##
## Adds players to [param car] until there is one per entry in
## [param positions] (local to the car). A player whose stream differs from
## [param stream] is given the new one and stopped. If [param auto_play] is true,
## any stopped player is started.
func _setup_players(players: Array[AudioStreamPlayer3D], car: Node3D, stream: AudioStream, positions: Array[Vector3], auto_play: bool = false) -> void:

	while players.size() < positions.size():
		
		var p = AudioStreamPlayer3D.new()
		car.add_child(p)
		players.append(p)

	for i in positions.size():
		
		var player = players[i]
		player.position = positions[i]
		
		if player.stream != stream:
			player.stream = stream
			player.stop()
		if auto_play == true and player.playing == false:
			player.play()


## Applies pitch and volume to audio players, matched by index.
##
## Players without a matching entry in [param pitches] or [param volumes_db] keep
## their current value. If [param play] is true, every player is started from the
## beginning.
func _update_players(players: Array[AudioStreamPlayer3D], pitches: Array[float] = [], volumes_db: Array[float] = [], play: bool = false) -> void:
	for i in players.size():
		if i < pitches.size():
			players[i].pitch_scale = pitches[i]
		if i < volumes_db.size():
			players[i].volume_db = volumes_db[i]
		if play == true:
			players[i].play()
