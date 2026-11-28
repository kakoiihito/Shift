extends Node



func sound_player_process(sound_data: RuntimeData.Sounds, values: Resource, wheels: Array[RayCast3D], car: RigidBody3D, engine_data: RuntimeData.Motor, wheel_data: RuntimeData.Wheels):
	_engine_audio(sound_data, values, wheels, car, engine_data)

func _engine_audio(sound_data: RuntimeData.Sounds, values: Resource, wheels: Array[RayCast3D], car: RigidBody3D, engine_data: RuntimeData.Motor) -> void:
	var axle_center = (wheels[0].global_position + wheels[1].global_position) * 0.5
	var engine_pos = car.to_local(axle_center)
	
	_setup_players(sound_data.engine_players, car, values.main_engine_sound, [engine_pos])

	var t = clampf(inverse_lerp(values.idle_rpm, values.max_rpm, engine_data.engine_rpm), 0.0, 1.0)
	var rpm = lerpf(values.idle_rpm, values.max_rpm, t)
	var pitch = rpm / values.sound_reference_rpm

	_update_players(sound_data.engine_players, [pitch])
	
func _setup_players(players: Array[AudioStreamPlayer3D], car: Node3D, stream: AudioStream, positions: Array[Vector3]) -> void:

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
		if not player.playing:
			player.play()

func _update_players(players: Array[AudioStreamPlayer3D], pitches: Array[float] = [], volumes_db: Array[float] = []) -> void:
	for i in players.size():
		if i < pitches.size():
			players[i].pitch_scale = pitches[i]
		if i < volumes_db.size():
			players[i].volume_db = volumes_db[i]
