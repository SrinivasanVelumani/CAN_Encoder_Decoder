#include "can_config.h"

#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <cstdint>
#include <cmath>
#include <iomanip>
#include <vector>
#include <array>
#include <algorithm>
#include <unordered_map>

static void encode_signal(const SignalDef& s, double physical, uint8_t data[8])
{
    int64_t raw = static_cast<int64_t>(std::round((physical - s.offset) / s.scale));

    if (s.is_signed) {
        int64_t lo = -(1LL << (s.length - 1));
        int64_t hi =  (1LL << (s.length - 1)) - 1;
        raw = std::max(lo, std::min(hi, raw));
    } else {
        int64_t hi = (1LL << s.length) - 1;
        raw = std::max((int64_t)0, std::min(hi, raw));
    }

    uint64_t uraw = static_cast<uint64_t>(raw);

    if (s.little_endian) {
        for (int i = 0; i < s.length; ++i) {
            int bit = s.start_bit + i;
            int B = bit / 8, b = bit % 8;
            if (B >= 8) break;
            if ((uraw >> i) & 1u)
                data[B] |=  (uint8_t)(1u << b);
            else
                data[B] &= ~(uint8_t)(1u << b);
        }
    } else {
        int bit = s.start_bit;
        for (int i = s.length - 1; i >= 0; --i) {
            int B = bit / 8, b = bit % 8;
            if (B < 8) {
                if ((uraw >> i) & 1u)
                    data[B] |=  (uint8_t)(1u << b);
                else
                    data[B] &= ~(uint8_t)(1u << b);
            }
            (b == 0) ? (bit = (B + 1) * 8 + 7) : --bit;
        }
    }
}


static std::string format_line(double ts, const char* iface,
                                uint32_t id, const uint8_t data[8], int dlc)
{
    std::ostringstream o;
    o << "(" << std::fixed << std::setprecision(6) << ts << ") "
      << iface << " "
      << std::uppercase << std::hex << std::setw(3) << std::setfill('0') << id << "#";
    for (int i = 0; i < dlc; ++i)
        o << std::uppercase << std::hex << std::setw(2) << std::setfill('0')
          << static_cast<int>(data[i]);
    return o.str();
}


struct EncodeRequest {
    double      timestamp;
    const char* msg_name;
    const char* sig_name;
    double      value;
};


static std::vector<EncodeRequest> load_csv(const std::string& path,
                                           std::vector<std::string>& strings)
{
    std::vector<EncodeRequest> reqs;
    std::ifstream f(path);
    if (!f.is_open()) { std::cerr << "Error: cannot open CSV: " << path << "\n"; return reqs; }

    auto trim = [](std::string s) {
        size_t a = s.find_first_not_of(" \t\r\n");
        size_t b = s.find_last_not_of(" \t\r\n");
        return (a == std::string::npos) ? std::string{} : s.substr(a, b - a + 1);
    };

    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ss(line);
        std::string ts_s, msg, sig, val_s;
        if (!std::getline(ss, ts_s, ',')) continue;
        if (!std::getline(ss, msg,  ',')) continue;
        if (!std::getline(ss, sig,  ',')) continue;
        if (!std::getline(ss, val_s, ',')) continue;
        ts_s = trim(ts_s); msg = trim(msg); sig = trim(sig); val_s = trim(val_s);
        // store strings so we can hand out stable char* pointers
        strings.push_back(msg);  const char* mp = strings.back().c_str();
        strings.push_back(sig);  const char* sp = strings.back().c_str();
        reqs.push_back({ std::stod(ts_s), mp, sp, std::stod(val_s) });
    }
    return reqs;
}

// ─────────────────────────────────────────────────────────────────────────────

int main(int argc, char* argv[])
{
    const std::string out_path = (argc >= 2) ? argv[1] : CAN_ENCODE_OUT;
    const std::string csv_path = (argc >= 3) ? argv[2] : "";

    // Build a lookup: "msg_name.sig_name" → index in CAN_SIGNALS
    std::unordered_map<std::string, size_t> sig_map;
    // Also: msg_name → DLC (assume 8 if not overridden)
    std::unordered_map<std::string, int> dlc_map;
    for (size_t i = 0; i < CAN_SIGNALS.size(); ++i) {
        sig_map[std::string(CAN_SIGNALS[i].msg_name) + "." + CAN_SIGNALS[i].name] = i;
        dlc_map[CAN_SIGNALS[i].msg_name] = 8; // default DLC
    }

    // Build encode requests
    std::vector<std::string> csv_strings; // lifetime owner for CSV strings
    std::vector<EncodeRequest> requests;
    if (!csv_path.empty()) {
        requests = load_csv(csv_path, csv_strings);
        if (requests.empty()) { std::cerr << "No requests loaded.\n"; return 1; }
    } else {
        // Demo: uses only msg_name + sig_name from CAN_SIGNALS — no hardcoded IDs/bits
        requests = {
            {1546909041.536014, "STEERING_ANGLE", "STEERING_WHEEL_ANGLE", -12.8},
            {1546909041.547107, "STEERING_ANGLE", "STEERING_WHEEL_ANGLE", -11.5},
            {1546909041.556119, "STEERING_ANGLE", "STEERING_WHEEL_ANGLE", -10.2},
            {1546909041.567357, "STEERING_ANGLE", "STEERING_WHEEL_ANGLE",  -9.0},
            {1546909041.540000, "BRAKE_PRESSURE", "BRAKE_PRESSURE",         2.5},
            {1546909041.550000, "BRAKE_PRESSURE", "BRAKE_PRESSURE",         3.0},
            {1546909041.560000, "BRAKE_PRESSURE", "BRAKE_PRESSURE",         4.2},
            {1546909041.570000, "BRAKE_PRESSURE", "BRAKE_PRESSURE",         5.8},
            {1546909041.545000, "WHEEL_SPEED",    "LEFT_FRONT",            30.0},
            {1546909041.545000, "WHEEL_SPEED",    "RIGHT_FRONT",           30.1},
            {1546909041.545000, "WHEEL_SPEED",    "LEFT_REAR",             29.9},
            {1546909041.545000, "WHEEL_SPEED",    "RIGHT_REAR",            29.8},
            {1546909041.555000, "WHEEL_SPEED",    "LEFT_FRONT",            31.0},
            {1546909041.555000, "WHEEL_SPEED",    "RIGHT_FRONT",           31.2},
            {1546909041.555000, "WHEEL_SPEED",    "LEFT_REAR",             30.8},
            {1546909041.555000, "WHEEL_SPEED",    "RIGHT_REAR",            30.9},
        };
    }

    // Group signals into frames keyed by (timestamp, msg_id) so multi-signal
    // messages are merged into one candump line
    using FrameKey = std::pair<double, uint32_t>;
    struct FKHash {
        size_t operator()(const FrameKey& k) const {
            return std::hash<double>{}(k.first) ^ ((size_t)k.second << 16);
        }
    };
    std::unordered_map<FrameKey, std::array<uint8_t, 8>, FKHash> frame_data;
    std::vector<std::pair<FrameKey, std::string>> ordered_keys; // preserves insertion order

    std::ofstream out(out_path);
    if (!out.is_open()) { std::cerr << "Error: cannot open: " << out_path << "\n"; return 1; }

    std::cout << "\n=== CAN Encoder ===\nOutput: " << out_path << "\n\n"
              << std::left
              << std::setw(20) << "Timestamp"
              << std::setw(20) << "Message"
              << std::setw(28) << "Signal"
              << std::setw(10) << "Value"
              << "Candump line\n"
              << std::string(100, '-') << "\n";

    int encoded = 0, errors = 0;
    for (const auto& req : requests) {
        std::string key_str = std::string(req.msg_name) + "." + req.sig_name;
        auto it = sig_map.find(key_str);
        if (it == sig_map.end()) {
            std::cerr << "Unknown signal: " << key_str << "\n";
            errors++; continue;
        }
        const SignalDef& s = CAN_SIGNALS[it->second];
        FrameKey fk = { req.timestamp, s.msg_id };

        if (frame_data.find(fk) == frame_data.end()) {
            frame_data[fk].fill(0);
            ordered_keys.push_back({ fk, req.msg_name });
        }
        encode_signal(s, req.value, frame_data[fk].data());

        // Print incremental line so progress is visible
        std::string cline = format_line(req.timestamp, CAN_IFACE, s.msg_id,
                                        frame_data[fk].data(),
                                        dlc_map.count(req.msg_name) ? dlc_map[req.msg_name] : 8);
        std::cout << std::left
                  << std::setw(20) << std::fixed << std::setprecision(6) << req.timestamp
                  << std::setw(20) << req.msg_name
                  << std::setw(28) << req.sig_name
                  << std::setw(10) << std::setprecision(4) << req.value
                  << cline << "\n";
        encoded++;
    }

    // Write final (fully-merged) frames to output file
    for (const auto& [fk, msg_name] : ordered_keys) {
        int dlc = dlc_map.count(msg_name) ? dlc_map[msg_name] : 8;
        out << format_line(fk.first, CAN_IFACE, fk.second,
                           frame_data[fk].data(), dlc) << "\n";
    }

    std::cout << "\nSignals encoded : " << encoded  << "  errors: " << errors << "\n"
              << "Frames written  : " << ordered_keys.size() << "\n"
              << "Saved to        : " << out_path << "\n";
    return 0;
}
