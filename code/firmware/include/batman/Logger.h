#pragma once
#include <Arduino.h>
#include "config.h"

enum class LogLevel : uint8_t
{
    NONE = 0,
    ERROR,
    WARN,
    INFO,
    DEBUG
};

enum class Module : uint8_t
{
    GLOBAL = 0,
    NETWORK,
    VEHICLE,
    ACTUATOR
};

struct ModuleLogConfig
{
    LogLevel level;
};

// Module names for readable logging (internal linkage)
static const char *moduleNames[] = {
    "GLOBAL",
    "NETWORK",
    "VEHICLE",
    "ACTUATOR"};

/* Map a provided token to an internal numeric value without polluting
 * the global macro namespace. Supported token forms include: INFO, WARN,
 * DEBUG, NONE, ERROR and the prefixed variants LOG_INFO, LOG_WARN, etc.
 *
 * Mechanism: define internal __BATMAN_LOG_<TOKEN> numeric values and
 * use token-pasting to map the user-supplied token to the numeric value.
 */

// Default log level if not specified via build flag
#ifndef GLOBAL_LOG_LEVEL
#define GLOBAL_LOG_LEVEL 3 // Default to INFO
#endif

// Per-module log level configuration (controlled by GLOBAL_LOG_LEVEL build flag).
// Use non-const so levels can be changed at runtime via the setter below.
static ModuleLogConfig moduleLevels[] = {
    {static_cast<LogLevel>(GLOBAL_LOG_LEVEL)}, // GLOBAL
    {static_cast<LogLevel>(GLOBAL_LOG_LEVEL)}, // NETWORK
    {static_cast<LogLevel>(GLOBAL_LOG_LEVEL)}, // VEHICLE
    {static_cast<LogLevel>(GLOBAL_LOG_LEVEL)}  // ACTUATOR
};

// Runtime helpers to adjust logging levels
inline void setModuleLogLevel(Module m, LogLevel level)
{
    moduleLevels[static_cast<uint8_t>(m)].level = level;
}

inline void setGlobalLogLevel(LogLevel level)
{
    for (size_t i = 0; i < sizeof(moduleLevels) / sizeof(moduleLevels[0]); ++i)
    {
        moduleLevels[i].level = level;
    }
}

/* Sanity check: moduleNames and moduleLevels should have same length */
static_assert((sizeof(moduleNames) / sizeof(moduleNames[0])) == (sizeof(moduleLevels) / sizeof(moduleLevels[0])), "moduleNames/moduleLevels size mismatch");

// Core logging macro
#define LOG_MODULE(mod, lvl, msg)                                                                             \
    do                                                                                                        \
    {                                                                                                         \
        if (static_cast<uint8_t>(lvl) <= static_cast<uint8_t>(moduleLevels[static_cast<uint8_t>(mod)].level)) \
        {                                                                                                     \
            Serial.print(millis());                                                                           \
            Serial.print(" ms [");                                                                            \
            Serial.print(moduleNames[static_cast<uint8_t>(mod)]);                                             \
            Serial.print("] ");                                                                               \
            Serial.println(msg);                                                                              \
        }                                                                                                     \
    } while (0)

#define LOG_F(mod, lvl, fmt, ...)                                                                             \
    do                                                                                                        \
    {                                                                                                         \
        if (static_cast<uint8_t>(lvl) <= static_cast<uint8_t>(moduleLevels[static_cast<uint8_t>(mod)].level)) \
        {                                                                                                     \
            char _buf[128];                                                                                   \
            snprintf(_buf, sizeof(_buf), fmt, __VA_ARGS__);                                                   \
            Serial.print(millis());                                                                           \
            Serial.print(" ms [");                                                                            \
            Serial.print(moduleNames[static_cast<uint8_t>(mod)]);                                             \
            Serial.print("] ");                                                                               \
            Serial.println(_buf);                                                                             \
        }                                                                                                     \
    } while (0)

#define LOG_ERROR_MOD(mod, msg) LOG_MODULE(mod, LogLevel::ERROR, msg)
#define LOG_WARN_MOD(mod, msg) LOG_MODULE(mod, LogLevel::WARN, msg)
#define LOG_INFO_MOD(mod, msg) LOG_MODULE(mod, LogLevel::INFO, msg)
#define LOG_DEBUG_MOD(mod, msg) LOG_MODULE(mod, LogLevel::DEBUG, msg)

#define LOG_ERROR_F(mod, fmt, ...) LOG_F(mod, LogLevel::ERROR, fmt, __VA_ARGS__)
#define LOG_WARN_F(mod, fmt, ...) LOG_F(mod, LogLevel::WARN, fmt, __VA_ARGS__)
#define LOG_INFO_F(mod, fmt, ...) LOG_F(mod, LogLevel::INFO, fmt, __VA_ARGS__)
#define LOG_DEBUG_F(mod, fmt, ...) LOG_F(mod, LogLevel::DEBUG, fmt, __VA_ARGS__)

inline void LOG_DEBUG_IP(Module mod, const IPAddress &ip)
{
    char buf[16];
    snprintf(buf, sizeof(buf), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
    LOG_DEBUG_MOD(mod, buf);
}
