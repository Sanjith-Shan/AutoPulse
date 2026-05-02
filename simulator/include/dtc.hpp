#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "plant.hpp"

namespace autopulse {

// A Diagnostic Trouble Code as stored by an ISO 14229 server. The code is a 3 byte
// value packed into the low 24 bits and the status is the ISO 14229 statusOfDTC
// bitfield. The description is a static string owned elsewhere.
struct DTC {
    uint32_t code;
    uint8_t status;
    const char* description;
};

// ISO 14229 statusOfDTC bit positions.
enum DtcStatusBit : uint8_t {
    kTestFailed = 1u << 0,
    kTestFailedThisOperationCycle = 1u << 1,
    kPendingDTC = 1u << 2,
    kConfirmedDTC = 1u << 3,
    kTestNotCompletedSinceLastClear = 1u << 4,
    kTestFailedSinceLastClear = 1u << 5,
    kTestNotCompletedThisOperationCycle = 1u << 6,
    kWarningIndicatorRequested = 1u << 7,
};

// Renders a 3 byte DTC code into its SAE J2012 display string such as "P0C15".
// The top two bits of the first code byte select the letter and the failure type
// byte (the low byte) is not part of the display string.
std::string format_dtc(uint32_t code);

class DTCStore {
public:
    DTCStore();

    // Drives the status bits for one code. testFailed follows the current condition
    // and testFailedSinceLastClear latches. Confirmation is handled by evaluate so a
    // direct set is used by tests and injected faults.
    void set(uint32_t code, bool failing);

    void clear_all();

    std::vector<DTC> snapshot_by_status_mask(uint8_t mask) const;

    size_t count() const;

    // Evaluates every known DTC condition against the plant. Called once per sim step.
    // Real ECUs debounce a fault across several samples so a single noisy reading does
    // not latch a code, so a condition must hold for kDebounceThreshold consecutive
    // calls before the code becomes confirmed.
    void evaluate(const PlantState& s);

private:
    struct Entry {
        uint32_t code;
        uint8_t status;
        const char* description;
        // How many consecutive evaluate calls the condition has held. Used to debounce
        // before promoting a code to confirmed.
        uint8_t debounce;
    };

    // Applies one condition result to an entry, handling debounce and latching.
    void apply(Entry& e, bool failing);

    std::vector<Entry> entries_;

    static constexpr uint8_t kDebounceThreshold = 3;
};

}  // namespace autopulse
