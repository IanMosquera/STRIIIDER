#pragma once

#include <px4_platform_common/module.h>
#include <px4_platform_common/getopt.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <drivers/drv_hrt.h>
#include <perf/perf_counter.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/airmar_wx.h>

using namespace time_literals;

class AirmarWx : public ModuleBase, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;   // PX4 v1.18+: holds this module's instance and task id

	AirmarWx(const char *port, int baudrate);
	~AirmarWx() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	int init();
	int print_status() override;

private:
	void Run() override;
	int  open_port();
	void parse_char(char c);
	void handle_sentence();
	void publish(hrt_abstime sample_time);
	static float field_to_float(const char *s);

	static constexpr size_t MAX_LINE   = 96;   // NMEA sentences are at most 82 chars
	static constexpr int    MAX_FIELDS = 24;

	char _port[20] {};
	int  _baudrate{4800};
	int  _fd{-1};

	char     _line[MAX_LINE] {};   // sentence without the leading '$'
	size_t   _line_len{0};
	bool     _in_sentence{false};
	uint32_t _error_count{0};

	airmar_wx_s _data{};      // latest value of every field

	uORB::Publication<airmar_wx_s> _pub{ORB_ID(airmar_wx)};

	perf_counter_t _read_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": read")};
	perf_counter_t _frame_perf{perf_alloc(PC_COUNT, MODULE_NAME": sentences")};
	perf_counter_t _err_perf{perf_alloc(PC_COUNT, MODULE_NAME": checksum errors")};
};
