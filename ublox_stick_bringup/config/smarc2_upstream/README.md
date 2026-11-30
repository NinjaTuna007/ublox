# Proposed smarc2 changes

`waraps_level1.yaml` here is a `str_json_mqtt_bridge` config for a sensor-only
agent: it forwards `heartbeat` and `sensor_info` and takes `abort`, with no exec
or TST topics. The sensors need no entry, because the bridge finds every
`waraps/sensor/*` topic under the robot as it appears. It is meant for
`str_json_mqtt_bridge/config/` on smarc2, next to `waraps.yaml`. Once it is
there, `stick_bringup.sh` can point `WARAPS_CONFIG` at the installed copy
instead of `ublox_stick_bringup/config/waraps_level1.yaml`.

`sound_velocity` needs no change in smarc2. `waraps_vehicle` lists every
`waraps/sensor/*` string topic under the robot in `sensor_info`.
