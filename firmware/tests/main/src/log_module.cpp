#include <zephyr/logging/log.h>

// firmware/main's adapters log to the module its main.cpp registers.
LOG_MODULE_REGISTER(wallckr, LOG_LEVEL_INF);
