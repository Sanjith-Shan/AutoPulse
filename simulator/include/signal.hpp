#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

#include "can_frame.hpp"

namespace autopulse {

enum class ByteOrder {
    LittleEndian,  // Intel, @1 in a DBC file. start_bit is the LSB position.
    BigEndian      // Motorola, @0 in a DBC file. start_bit is the MSB position.
};

// One signal packed into a CAN frame's payload, described the same way a DBC file
// describes it. Physical value equals raw times factor plus offset.
struct Signal {
    std::string name;
    uint16_t start_bit = 0;
    uint16_t bit_length = 1;
    ByteOrder byte_order = ByteOrder::LittleEndian;
    bool is_signed = false;
    double factor = 1.0;
    double offset = 0.0;
    double minimum = 0.0;
    double maximum = 0.0;
    std::string unit;
};

namespace detail {

// Maps a DBC bit position to an MSB first linear index.
//
// DBC numbers bits as byte * 8 + bit_in_byte, where bit_in_byte 0 is the LSB.
// Motorola signals walk bits downward inside a byte and then continue at the MSB
// of the following byte. Re-indexing so that consecutive indices follow that walk
// turns the awkward traversal into a plain loop.
//
// Byte 0 bit 7 maps to 0, byte 0 bit 0 maps to 7, byte 1 bit 7 maps to 8.
inline uint32_t msb_index(uint32_t dbc_bit) {
    const uint32_t byte = dbc_bit / 8;
    const uint32_t bit_in_byte = dbc_bit % 8;
    return byte * 8 + (7 - bit_in_byte);
}

inline uint64_t max_raw(uint16_t bit_length) {
    return bit_length >= 64 ? ~0ULL : (1ULL << bit_length) - 1ULL;
}

}  // namespace detail

// Pulls bit_length bits out of the payload and returns them zero extended.
inline uint64_t extract_raw(const std::array<uint8_t, 8>& data, const Signal& sig) {
    uint64_t raw = 0;
    if (sig.byte_order == ByteOrder::LittleEndian) {
        for (uint16_t i = 0; i < sig.bit_length; ++i) {
            const uint32_t pos = sig.start_bit + i;
            if (pos >= 64) break;
            const uint64_t bit = (data[pos / 8] >> (pos % 8)) & 1ULL;
            raw |= bit << i;
        }
    } else {
        const uint32_t start = detail::msb_index(sig.start_bit);
        for (uint16_t i = 0; i < sig.bit_length; ++i) {
            const uint32_t m = start + i;
            if (m >= 64) break;
            const uint32_t byte = m / 8;
            const uint32_t bit_in_byte = 7 - (m % 8);
            const uint64_t bit = (data[byte] >> bit_in_byte) & 1ULL;
            raw = (raw << 1) | bit;  // most significant bit arrives first
        }
    }
    return raw;
}

// Writes bit_length bits of raw into the payload, leaving every other bit alone.
inline void insert_raw(std::array<uint8_t, 8>& data, const Signal& sig, uint64_t raw) {
    if (sig.byte_order == ByteOrder::LittleEndian) {
        for (uint16_t i = 0; i < sig.bit_length; ++i) {
            const uint32_t pos = sig.start_bit + i;
            if (pos >= 64) break;
            const uint8_t mask = static_cast<uint8_t>(1u << (pos % 8));
            if ((raw >> i) & 1ULL) {
                data[pos / 8] |= mask;
            } else {
                data[pos / 8] &= static_cast<uint8_t>(~mask);
            }
        }
    } else {
        const uint32_t start = detail::msb_index(sig.start_bit);
        for (uint16_t i = 0; i < sig.bit_length; ++i) {
            const uint32_t m = start + i;
            if (m >= 64) break;
            const uint32_t byte = m / 8;
            const uint32_t bit_in_byte = 7 - (m % 8);
            // Bit i counted from the value's MSB.
            const uint64_t bit = (raw >> (sig.bit_length - 1 - i)) & 1ULL;
            const uint8_t mask = static_cast<uint8_t>(1u << bit_in_byte);
            if (bit) {
                data[byte] |= mask;
            } else {
                data[byte] &= static_cast<uint8_t>(~mask);
            }
        }
    }
}

// Sign extends a raw field that was stored in two's complement.
inline int64_t sign_extend(uint64_t raw, uint16_t bit_length) {
    if (bit_length == 0 || bit_length >= 64) return static_cast<int64_t>(raw);
    const uint64_t sign_bit = 1ULL << (bit_length - 1);
    if (raw & sign_bit) {
        return static_cast<int64_t>(raw | ~(detail::max_raw(bit_length)));
    }
    return static_cast<int64_t>(raw);
}

inline double decode_signal(const std::array<uint8_t, 8>& data, const Signal& sig) {
    const uint64_t raw = extract_raw(data, sig);
    const double scaled = sig.is_signed ? static_cast<double>(sign_extend(raw, sig.bit_length))
                                        : static_cast<double>(raw);
    return scaled * sig.factor + sig.offset;
}

inline void encode_signal(std::array<uint8_t, 8>& data, const Signal& sig, double physical) {
    // Real ECUs clamp before they encode. Wrapping a value that overflows its field
    // would silently produce a wildly wrong reading downstream.
    const double lo = sig.is_signed
                          ? -static_cast<double>(1ULL << (sig.bit_length - 1))
                          : 0.0;
    const double hi = sig.is_signed
                          ? static_cast<double>((1ULL << (sig.bit_length - 1)) - 1ULL)
                          : static_cast<double>(detail::max_raw(sig.bit_length));

    double raw_f = std::round((physical - sig.offset) / sig.factor);
    raw_f = std::clamp(raw_f, lo, hi);

    uint64_t raw;
    if (sig.is_signed) {
        raw = static_cast<uint64_t>(static_cast<int64_t>(raw_f)) & detail::max_raw(sig.bit_length);
    } else {
        raw = static_cast<uint64_t>(raw_f);
    }
    insert_raw(data, sig, raw);
}

}  // namespace autopulse
