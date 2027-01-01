#include "logger.h"

// Define the global log level variable
LogLevel currentLogLevel;

// Initialize the logger
void logger_init(LogLevel initialLevel) {
  currentLogLevel = initialLevel;
  LOG_INFO("Logger initialized with level %s", levelToString(initialLevel));
}

// Helper function to convert log level enum to string
const char* levelToString(LogLevel level) {
  switch (level) {
    case LOG_LEVEL_NONE:    return "NONE";
    case LOG_LEVEL_ERROR:   return "ERROR";
    case LOG_LEVEL_WARN:    return "WARN";
    case LOG_LEVEL_INFO:    return "INFO";
    case LOG_LEVEL_DEBUG:   return "DEBUG";
    case LOG_LEVEL_VERBOSE: return "VERBOSE";
    default:                return "UNKNOWN";
  }
}
