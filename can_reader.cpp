/**
 * can_reader.cpp  —  CAN log decoder
 *
 * All signal definitions (IDs, bit positions, scale, offset, unit …) come
 * from can_config.h.  To support a different vehicle, only edit that file.
 *
 * Usage:
 *   can_reader [log_file] [output_txt]
 *
 * Defaults (set in can_config.h):
 *   log_file   = CAN_LOG_FILE
 *   output_txt = CAN_DECODE_OUT
 */

#include "can_config.h"

#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <cstdint>
#include <iomanip>
#include <algorithm>
#include <unordered_map>

static double decode_signal(const SignalDef& s, const uint8_t data[8])
{
    uint64_t raw = 0;

    if (s.little_endian) {
        // Intel / little-endian: start_bit is the LSB position
        for (int i = 0; i < s.length; ++i) {
            int bit = s.start_bit + i;
            int B = bit / 8, b = bit % 8;
            if (B < 8 && ((data[B] >> b) & 1u))
                raw |= (1ULL << i);
        }
    } else {
        // Motorola / big-endian: start_bit is the MSB position
        int bit = s.start_bit;
        for (int i = s.length - 1; i >= 0; --i) {
            int B = bit / 8, b = bit % 8;
            if (B < 8 && ((data[B] >> b) & 1u))
                raw |= (1ULL << i);
            (b == 0) ? (bit = (B + 1) * 8 + 7) : --bit;
        }
    }

    if (s.is_signed && s.length > 0) {
        uint64_t sign_bit = 1ULL << (s.length - 1);
        if (raw & sign_bit)
            raw |= ~((sign_bit << 1) - 1);   // sign-extend
        return static_cast<double>(static_cast<int64_t>(raw)) * s.scale + s.offset;
    }
    return static_cast<double>(raw) * s.scale + s.offset;
}

// ── Parse one candump line ────────────────────────────────────────────────────
static bool parse_candump(const std::string& line,
                          double& ts, uint32_t& msg_id, uint8_t data[8])
{
    if (line.empty() || line[0] != '(') return false;
    std::istringstream ss(line);
    std::string ts_f, iface, id_data;
    if (!(ss >> ts_f >> iface >> id_data)) return false;
    if (ts_f.size() < 2) return false;
    ts = std::stod(ts_f.substr(1, ts_f.size() - 2));

    auto hash = id_data.find('#');
    if (hash == std::string::npos) return false;
    msg_id = static_cast<uint32_t>(std::stoul(id_data.substr(0, hash), nullptr, 16));

    std::string hex = id_data.substr(hash + 1);
    if (hex.size() % 2 != 0) hex = "0" + hex;
    size_t nb = std::min(hex.size() / 2, (size_t)8);
    std::fill(data, data + 8, 0);
    for (size_t i = 0; i < nb; ++i)
        data[i] = static_cast<uint8_t>(std::stoul(hex.substr(i * 2, 2), nullptr, 16));
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────

int main(int argc, char* argv[])
{
    const std::string log_path = (argc >= 2) ? argv[1] : CAN_LOG_FILE;
    const std::string txt_path = (argc >= 3) ? argv[2] : CAN_DECODE_OUT;

    std::ifstream log_file(log_path);
    if (!log_file.is_open()) {
        std::cerr << "Error: cannot open log file: " << log_path << "\n";
        return 1;
    }
    std::ofstream txt_file(txt_path);
    if (!txt_file.is_open())
        std::cerr << "Warning: cannot open output file: " << txt_path << "\n";

    // Build a quick lookup: msg_id → [indices into CAN_SIGNALS]
    std::unordered_map<uint32_t, std::vector<size_t>> id_map;
    for (size_t i = 0; i < CAN_SIGNALS.size(); ++i)
        id_map[CAN_SIGNALS[i].msg_id].push_back(i);

    // Column widths
    const int W_TS = 20, W_MSG = 20, W_SIG = 28, W_VAL = 12;

    auto write_header = [&](std::ostream& os) {
        os << std::left
           << std::setw(W_TS)  << "Timestamp"
           << std::setw(W_MSG) << "Message"
           << std::setw(W_SIG) << "Signal"
           << std::setw(W_VAL) << "Value"
           << "Unit\n"
           << std::string(84, '-') << "\n";
    };

    std::cout << "\n=== CAN Decoder ===\nLog: " << log_path << "\n\n";
    write_header(std::cout);
    if (txt_file.is_open()) {
        txt_file << "=== CAN Decoder ===\nLog: " << log_path << "\n\n";
        write_header(txt_file);
    }

    std::unordered_map<uint32_t, int>               frame_count;
    std::unordered_map<std::string, std::vector<double>> sig_values;

    std::string line;
    while (std::getline(log_file, line)) {
        double   ts;
        uint32_t msg_id;
        uint8_t  data[8];
        if (!parse_candump(line, ts, msg_id, data)) continue;

        auto it = id_map.find(msg_id);
        if (it == id_map.end()) continue;   // message not in config

        frame_count[msg_id]++;

        for (size_t idx : it->second) {
            const SignalDef& s = CAN_SIGNALS[idx];
            double val = decode_signal(s, data);

            auto emit = [&](std::ostream& os) {
                os << std::left
                   << std::setw(W_TS)  << std::fixed << std::setprecision(6) << ts
                   << std::setw(W_MSG) << s.msg_name
                   << std::setw(W_SIG) << s.name
                   << std::setw(W_VAL) << std::setprecision(4) << val
                   << s.unit << "\n";
            };
            emit(std::cout);
            if (txt_file.is_open()) emit(txt_file);

            sig_values[std::string(s.msg_name) + "." + s.name].push_back(val);
        }
    }


    auto write_summary = [&](std::ostream& os) {
        os << "\n" << std::string(84, '=') << "\n"
           << "Summary\n"
           << std::string(84, '-') << "\n";

        for (auto& [id, cnt] : frame_count) {
            auto jt = id_map.find(id);
            const char* name = (jt != id_map.end() && !jt->second.empty())
                               ? CAN_SIGNALS[jt->second[0]].msg_name : "unknown";
            os << "  " << std::left << std::setw(24) << name
               << " frames: " << cnt << "\n";
        }

        os << "\nSignal statistics:\n";
        for (auto& [key, vals] : sig_values) {
            if (vals.empty()) continue;
            double mn   = *std::min_element(vals.begin(), vals.end());
            double mx   = *std::max_element(vals.begin(), vals.end());
            double sum  = 0; for (double v : vals) sum += v;
            double mean = sum / static_cast<double>(vals.size());
            os << "  " << std::left << std::setw(44) << key
               << " min=" << std::setprecision(3) << mn
               << " max=" << mx
               << " mean=" << mean << "\n";
        }
        os << std::string(84, '=') << "\n";
    };

    write_summary(std::cout);
    if (txt_file.is_open()) {
        write_summary(txt_file);
        std::cout << "\nOutput saved to: " << txt_path << "\n";
    }
    return 0;
}
