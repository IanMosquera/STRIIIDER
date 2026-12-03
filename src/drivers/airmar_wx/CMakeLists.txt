px4_add_module(
	MODULE drivers__airmar_wx
	MAIN airmar_wx
	SRCS
		AirmarWx.cpp
		AirmarWx.hpp
	MODULE_CONFIG
		module.yaml
	DEPENDS
		px4_work_queue
)

