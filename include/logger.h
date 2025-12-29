#pragma once

#include <iostream>
#include <string>
// #include <spdlog/spdlog.h>

enum class LogLevel {
    Trace,
    Debug,
    Info,
    Warn,
    Error,
    Critical,
    Off,
    Unknown
};


// Get the log level string from the environment variable
inline std::string getLogLevelFromEnvironment() {
    const char* envValue = std::getenv("LOG_LEVEL");
    if (envValue) {
        return std::string(envValue);
    } else {
        // spdlog::warn("LOG_LEVEL environment variable not set. Using default log level (info).");
        return "info";
    }
}

// Convert log level string to LogLevel enum
inline LogLevel parseLogLevel(const std::string& logLevelStr) {
    if (logLevelStr == "trace") {
        return LogLevel::Trace;
    } else if (logLevelStr == "debug") {
        return LogLevel::Debug;
    } else if (logLevelStr == "info") {
        return LogLevel::Info;
    } else if (logLevelStr == "warn" || logLevelStr == "warning") {
        return LogLevel::Warn;
    } else if (logLevelStr == "err" || logLevelStr == "error") {
        return LogLevel::Error;
    } else if (logLevelStr == "critical") {
        return LogLevel::Critical;
    } else if (logLevelStr == "off") {
        return LogLevel::Off;
    } else {
        // spdlog::warn("Unknown log level string: {}. Defaulting to 'info' level.", logLevelStr);
        return LogLevel::Unknown;
    }
}

// Convert LogLevel enum to spdlog::level::level_enum
inline spdlog::level::level_enum toSpdlogLevel(const std::string& logLevelStr) {
    LogLevel logLevel = parseLogLevel(logLevelStr);
    
    switch (logLevel) {
        case LogLevel::Trace:
            return 1; //spdlog::level::trace;
        case LogLevel::Debug:
            return 2; //spdlog::level::debug;
        case LogLevel::Info:
            return 3; //spdlog::level::info;
        case LogLevel::Warn:
            return 4; //spdlog::level::warn;
        case LogLevel::Error:
            return 5; //spdlog::level::err;
        case LogLevel::Critical:
            return 6; //spdlog::level::critical;
        case LogLevel::Off:
            return 7; //spdlog::level::off;
        default:
            // spdlog::warn("Unknown log level. Using default log level (info).");
            return 8; //spdlog::level::info;
    }
}
