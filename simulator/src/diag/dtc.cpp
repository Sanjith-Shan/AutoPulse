#include "dtc.hpp"

#include <cmath>

namespace autopulse {

std::string format_dtc(uint32_t code) {
    // Only the low 24 bits form a DTC. The first byte carries the category in its top
    // two bits and the remaining 14 bits plus the second byte form the numeric part.
    const uint8_t byte0 = static_cast<uint8_t>((code >> 16) & 0xFF);
    const uint8_t byte1 = static_cast<uint8_t>((code >> 8) & 0xFF);

    // Top two bits pick the SAE letter. 00 powertrain, 01 chassis, 10 body, 11 network.
    static const char letters[4] = {'P', 'C', 'B', 'U'};
    const char letter = letters[(byte0 >> 6) & 0x03];

    // The remaining 14 bits render as hex. The failure type byte (low byte) is dropped
    // from the display string.
    const uint32_t value = (static_cast<uint32_t>(byte0 & 0x3F) << 8) | byte1;

    static const char hex[] = "0123456789ABCDEF";
    std::string out;
    out.push_back(letter);
    out.push_back(hex[(value >> 12) & 0xF]);
    out.push_back(hex[(value >> 8) & 0xF]);
    out.push_back(hex[(value >> 4) & 0xF]);
    out.push_back(hex[value & 0xF]);
    return out;
}

DTCStore::DTCStore() {
    // The fixed catalogue of codes this ECU can raise. Order here is the report order.
    entries_ = {
        {0x0C1500u, 0, "Motor over-temperature", 0},
        {0x0C7300u, 0, "Inverter over-temperature", 0},
        {0x0C5400u, 0, "Drive motor over-current", 0},
        {0x0A0B00u, 0, "Battery isolation fault", 0},
        {0x0A8000u, 0, "Replace hybrid battery pack", 0},
    };
}

void DTCStore::apply(Entry& e, bool failing) {
    if (failing) {
        // testFailed always reflects the current sample. The since last clear latch
        // records that the test has failed at any point in this operation cycle.
        e.status |= kTestFailed;
        e.status |= kTestFailedThisOperationCycle;
        e.status |= kTestFailedSinceLastClear;

        if (e.debounce < kDebounceThreshold) {
            ++e.debounce;
        }
        // Debounce guards against a single noisy sample latching a fault. Only after the
        // condition has held for the full threshold does the code become confirmed.
        if (e.debounce >= kDebounceThreshold) {
            e.status |= kConfirmedDTC;
            e.status |= kPendingDTC;
        }
    } else {
        // The current condition has cleared, so testFailed drops. A confirmed code stays
        // confirmed until clear_all, which is why we never clear the confirmed bit here.
        e.status &= static_cast<uint8_t>(~kTestFailed);
        e.debounce = 0;
    }
}

void DTCStore::set(uint32_t code, bool failing) {
    for (auto& e : entries_) {
        if (e.code == code) {
            apply(e, failing);
            return;
        }
    }
}

void DTCStore::clear_all() {
    for (auto& e : entries_) {
        e.status = 0;
        e.debounce = 0;
    }
}

std::vector<DTC> DTCStore::snapshot_by_status_mask(uint8_t mask) const {
    std::vector<DTC> out;
    for (const auto& e : entries_) {
        // A DTC matches when any status bit selected by the mask is set. A zero mask
        // therefore matches nothing, which is the ISO 14229 behaviour.
        if ((e.status & mask) != 0) {
            out.push_back({e.code, e.status, e.description});
        }
    }
    return out;
}

size_t DTCStore::count() const {
    size_t n = 0;
    for (const auto& e : entries_) {
        if (e.status != 0) {
            ++n;
        }
    }
    return n;
}

void DTCStore::evaluate(const PlantState& s) {
    for (auto& e : entries_) {
        bool failing = false;
        switch (e.code) {
            case 0x0C1500u:
                failing = s.motor_temp_c > 120.0;
                break;
            case 0x0C7300u:
                failing = s.inverter_temp_c > 110.0;
                break;
            case 0x0C5400u:
                failing = std::fabs(s.motor_current_a) > 900.0;
                break;
            case 0x0A0B00u:
                failing = s.isolation_fault;
                break;
            case 0x0A8000u:
                failing = s.pack_soh_pct < 70.0;
                break;
            default:
                failing = false;
                break;
        }
        apply(e, failing);
    }
}

}  // namespace autopulse
