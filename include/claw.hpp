#pragma once
#include "config.hpp"

class ClawControl {
    bool armed = false;

public:
    // Require a released button at startup and after a disconnect or read error.
    int update(bool controlsEnabled, int l1) {
        if (!controlsEnabled || (l1 != 0 && l1 != 1)) armed = false;
        else if (l1 == 0) armed = true;
        return armed && l1 == 1 ? cfg::clawPower : 0;
    }
};
