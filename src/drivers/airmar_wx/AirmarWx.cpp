#include "AirmarWx.hpp"

#include <fcntl.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

AirmarWx::AirmarWx(const char *port, int baudrate) :
	ScheduledWorkItem(MODULE_NAME, px4::serial_port_to_wq(port)),
	_baudrate(baudrate)
{
	strncpy(_port, port, sizeof(_port) - 1);

	// nothing received yet
	_data.pressure_pa        = NAN;
	_data.air_temperature_c  = NAN;
	_data.wind_dir_true_deg  = NAN;
	_data.wind_dir_mag_deg   = NAN;
	_data.wind_speed_ms      = NAN;
	_data.wind_angle_rel_deg = NAN;
	_data.wind_speed_rel_ms  = NAN;
}

AirmarWx::~AirmarWx()
{
	ScheduleClear();
	if (_fd >= 0) { ::close(_fd); }
	perf_free(_read_perf);
	perf_free(_frame_perf);
	perf_free(_err_perf);
}

int AirmarWx::open_port()
{
	speed_t speed;
	switch (_baudrate) {
	case 4800:   speed = B4800;   break;   // WX200 default
	case 9600:   speed = B9600;   break;
	case 19200:  speed = B19200;  break;
	case 38400:  speed = B38400;  break;   // WX200 high-speed option
	case 57600:  speed = B57600;  break;
	case 115200: speed = B115200; break;
	default: PX4_ERR("unsupported baud %d", _baudrate); return PX4_ERROR;
	}

	_fd = ::open(_port, O_RDWR | O_NOCTTY | O_NONBLOCK);
	if (_fd < 0) { PX4_ERR("open %s failed", _port); return PX4_ERROR; }

	termios cfg{};
	tcgetattr(_fd, &cfg);
	cfg.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);   // 8N1, no flow control
	cfg.c_cflag |= CS8 | CREAD | CLOCAL;
	cfg.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);       // raw input
	cfg.c_iflag &= ~(IXON | IXOFF | IXANY | ICRNL | INLCR);
	cfg.c_oflag &= ~(OPOST | ONLCR);                      // raw output
	cfsetispeed(&cfg, speed);
	cfsetospeed(&cfg, speed);

	if (tcsetattr(_fd, TCSANOW, &cfg) < 0) {
		PX4_ERR("tcsetattr failed");
		::close(_fd);
		_fd = -1;
		return PX4_ERROR;
	}

	tcflush(_fd, TCIOFLUSH);
	return PX4_OK;
}

int AirmarWx::init()
{
	ScheduleOnInterval(20_ms);   // 50 Hz; at 4800 baud only ~10 bytes arrive per cycle
	return PX4_OK;
}

void AirmarWx::Run()
{
	if (should_exit()) {
		ScheduleClear();
		if (_fd >= 0) { ::close(_fd); _fd = -1; }
		exit_and_cleanup(desc);
		return;
	}

	if (_fd < 0 && open_port() != PX4_OK) {
		return;                  // try again next cycle
	}

	perf_begin(_read_perf);
	char buf[64];
	int n;
	while ((n = ::read(_fd, buf, sizeof(buf))) > 0) {
		for (int i = 0; i < n; i++) {
			parse_char(buf[i]);
		}
	}
	perf_end(_read_perf);
}

// Collect characters between '$' and the line end into _line.
void AirmarWx::parse_char(char c)
{
	if (c == '$') {                      // start of a sentence
		_in_sentence = true;
		_line_len = 0;
		return;
	}

	if (!_in_sentence) { return; }

	if (c == '\r' || c == '\n') {        // end of a sentence
		_line[_line_len] = '\0';
		_in_sentence = false;
		handle_sentence();
		return;
	}

	if (_line_len < MAX_LINE - 1) {
		_line[_line_len++] = c;

	} else {                             // too long: not a valid sentence
		_in_sentence = false;
		_error_count++;
		perf_count(_err_perf);
	}
}

void AirmarWx::handle_sentence()
{
	// 1. Checksum: XOR of every character between '$' and '*'
	char *star = strchr(_line, '*');

	if (star == nullptr || strlen(star) < 3) {
		_error_count++; perf_count(_err_perf);
		return;
	}

	uint8_t sum = 0;
	for (const char *p = _line; p < star; p++) { sum ^= (uint8_t)*p; }

	if (sum != (uint8_t)strtol(star + 1, nullptr, 16)) {
		_error_count++; perf_count(_err_perf);
		return;
	}

	*star = '\0';                        // drop "*hh"

	// 2. Split on commas, keeping empty fields
	char *f[MAX_FIELDS];
	int nf = 0;
	f[nf++] = _line;
	for (char *p = _line; *p != '\0' && nf < MAX_FIELDS; p++) {
		if (*p == ',') { *p = '\0'; f[nf++] = p + 1; }
	}

	// 3. f[0] = talker + type, e.g. "WIMDA": match on the type only
	if (strlen(f[0]) != 5) { return; }
	const char *type = f[0] + 2;
	const hrt_abstime now = hrt_absolute_time();

	if (strcmp(type, "MDA") == 0 && nf >= 20) {
		_data.pressure_pa       = field_to_float(f[3]) * 1e5f;   // bar -> Pa
		_data.air_temperature_c = field_to_float(f[5]);
		_data.wind_dir_true_deg = field_to_float(f[13]);
		_data.wind_dir_mag_deg  = field_to_float(f[15]);
		_data.wind_speed_ms     = field_to_float(f[19]);
		publish(now);

	} else if (strcmp(type, "MWV") == 0 && nf >= 6) {
		if (f[5][0] != 'A') { return; }  // V = invalid reading
		if (f[2][0] != 'R') { return; }  // keep relative (apparent) wind only

		float speed = field_to_float(f[3]);
		switch (f[4][0]) {
		case 'N': speed *= 0.514444f; break;   // knots -> m/s
		case 'K': speed /= 3.6f;      break;   // km/h  -> m/s
		case 'M':                     break;   // already m/s
		default:  speed = NAN;        break;
		}

		_data.wind_angle_rel_deg = field_to_float(f[1]);
		_data.wind_speed_rel_ms  = speed;
		publish(now);
	}
	// every other sentence (GGA, VTG, HDT, XDR...) is ignored
}

float AirmarWx::field_to_float(const char *s)
{
	if (s == nullptr || *s == '\0') { return NAN; }   // empty = not reported
	return strtof(s, nullptr);
}

void AirmarWx::publish(hrt_abstime sample_time)
{
	_data.timestamp_sample = sample_time;
	_data.error_count = _error_count;
	_data.timestamp = hrt_absolute_time();
	_pub.publish(_data);
	perf_count(_frame_perf);
}

// One descriptor per module (PX4 v1.18+): links the shared start/stop/status code to this driver
ModuleBase::Descriptor AirmarWx::desc{task_spawn, custom_command, print_usage};

int AirmarWx::task_spawn(int argc, char *argv[])
{
	const char *device = nullptr;
	int baudrate = 4800;                 // WX200 default
	int ch, myoptind = 1;
	const char *myoptarg = nullptr;

	while ((ch = px4_getopt(argc, argv, "d:b:", &myoptind, &myoptarg)) != EOF) {
		switch (ch) {
		case 'd': device = myoptarg; break;
		case 'b': baudrate = atoi(myoptarg); break;
		default: return print_usage("unrecognized flag");
		}
	}

	if (device == nullptr) { return print_usage("missing -d <device>"); }

	AirmarWx *instance = new AirmarWx(device, baudrate);
	if (instance == nullptr) { PX4_ERR("alloc failed"); return PX4_ERROR; }

	desc.object.store(instance);
	desc.task_id = task_id_is_work_queue;

	if (instance->init() == PX4_OK) { return PX4_OK; }

	delete instance;
	desc.object.store(nullptr);
	desc.task_id = -1;
	return PX4_ERROR;
}

int AirmarWx::print_status()
{
	PX4_INFO("port %s, %d baud, %s", _port, _baudrate, _fd >= 0 ? "open" : "closed");
	PX4_INFO("wind %.1f m/s from %.0f deg true, %.1f C, %.0f Pa",
		 (double)_data.wind_speed_ms, (double)_data.wind_dir_true_deg,
		 (double)_data.air_temperature_c, (double)_data.pressure_pa);
	perf_print_counter(_read_perf);
	perf_print_counter(_frame_perf);
	perf_print_counter(_err_perf);
	return 0;
}

int AirmarWx::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int AirmarWx::print_usage(const char *reason)
{
	if (reason) { PX4_WARN("%s", reason); }

	PRINT_MODULE_DESCRIPTION("Airmar 200WX WeatherStation driver (NMEA 0183: MDA, MWV).");
	PRINT_MODULE_USAGE_NAME("airmar_wx", "driver");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_PARAM_STRING('d', nullptr, "<file:dev>", "Serial device", false);
	PRINT_MODULE_USAGE_PARAM_INT('b', 4800, 4800, 115200, "Baud rate", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

extern "C" __EXPORT int airmar_wx_main(int argc, char *argv[])
{
	return ModuleBase::main(AirmarWx::desc, argc, argv);
}
