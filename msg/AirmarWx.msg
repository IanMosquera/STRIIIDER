uint64 timestamp            # time of publication (microseconds since boot)
uint64 timestamp_sample     # time the last sentence finished arriving

# From $--MDA (meteorological composite). NaN = field not reported.
float32 pressure_pa         # barometric pressure [Pa]
float32 air_temperature_c   # air temperature [deg C]
float32 wind_dir_true_deg   # wind direction, degrees true
float32 wind_dir_mag_deg    # wind direction, degrees magnetic
float32 wind_speed_ms       # wind speed [m/s]

# From $--MWV,R (relative to the sensor's bow mark)
float32 wind_angle_rel_deg  # apparent wind angle [deg]
float32 wind_speed_rel_ms   # apparent wind speed [m/s]

uint32 error_count          # sentences rejected by checksum so far