#pragma once
/**
 * can_config.h  —  Vehicle CAN signal configuration
 *
 *
 * Each SignalDef describes one signal inside a CAN message:
 *   msg_id      : 32-bit CAN message ID (hex or decimal)
 *   msg_name    : human-readable message name (for display / output)
 *   name        : signal name
 *   start_bit   : LSB bit position (Intel/LE) or MSB bit position (Motorola/BE)
 *   length      : number of bits
 *   little_endian: true = Intel byte order (@1), false = Motorola byte order (@0)
 *   is_signed   : true = signed raw value ('-'), false = unsigned ('+')
 *   scale       : physical = raw * scale + offset
 *   offset      : see above
 *   unit        : physical unit string shown in output
 */

#include <cstdint>
#include <string>
#include <vector>

struct SignalDef {
    uint32_t    msg_id;
    const char* msg_name;
    const char* name;
    int         start_bit;
    int         length;
    bool        little_endian;   // true = Intel/LE (@1)
    bool        is_signed;       // true = signed   ('-')
    double      scale;
    double      offset;
    const char* unit;
};

#ifndef CAN_LOG_FILE
#  define CAN_LOG_FILE   "CAN_Dump/candump-2019-01-07_195721.log"
#endif
#ifndef CAN_DECODE_OUT
#  define CAN_DECODE_OUT "decoded_output.txt"
#endif
#ifndef CAN_ENCODE_OUT
#  define CAN_ENCODE_OUT "encoded_output.txt"
#endif
#ifndef CAN_IFACE
#  define CAN_IFACE      "can0"
#endif

// msg_id, msg_name, signal_name, start_bit, length, little_endian, is_signed, scale, offset, unit
static const std::vector<SignalDef> CAN_SIGNALS = {
    { 0x220, "BRAKE_PRESSURE",  "BRAKE_PRESSURE",       32, 12, true,  false, 0.1,     0.0, "bar"     },
    { 0x2B0, "STEERING_ANGLE",  "STEERING_WHEEL_ANGLE",  0, 16, true,  true,  0.1,     0.0, "degrees" },
    { 0x4B0, "WHEEL_SPEED",     "LEFT_FRONT",            0, 12, true,  false, 0.03125, 0.0, "kph"     },
    { 0x4B0, "WHEEL_SPEED",     "RIGHT_FRONT",          16, 12, true,  false, 0.03125, 0.0, "kph"     },
    { 0x4B0, "WHEEL_SPEED",     "LEFT_REAR",            32, 12, true,  false, 0.03125, 0.0, "kph"     },
    { 0x4B0, "WHEEL_SPEED",     "RIGHT_REAR",           48, 12, true,  false, 0.03125, 0.0, "kph"     },
};
