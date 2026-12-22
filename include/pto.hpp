#pragma once
#include "config.hpp"
#include <cmath>

enum class Mode {
    drive, stoppingDrive, engaging, lifting, liftIdle, closing, stoppingLift,
    disengaging, fault
};

struct Positions {
    double left, right;
};

struct Output {
    Mode mode;
    bool valve;
    Positions target;
    bool startClose;
};

class Pto {
    Mode mode = Mode::drive;
    std::uint32_t since = 0;
    Positions bottom{};
    bool closeRequested = false;
    bool downHeld = false;

    void enter(Mode next, std::uint32_t now) {
        mode = next;
        since = now;
    }

public:
    bool inDrive() const { return mode == Mode::drive; }

    // R1 is held. An R2 edge latches a return to the encoders' pre-raise readings.
    Output update(std::uint32_t now, bool up, bool down, Positions pos, bool enabled = true) {
        const bool cancel = !enabled || (up && down);
        const bool tap = down && !downHeld;
        downHeld = down || !enabled;
        up = up && !cancel;
        if (cancel || up) closeRequested = false;
        else if (tap && (mode == Mode::engaging || mode == Mode::lifting ||
                         mode == Mode::liftIdle || mode == Mode::closing))
            closeRequested = !closeRequested;

        const auto elapsed = now - since;
        const bool valid = std::isfinite(pos.left) && std::isfinite(pos.right);
        const double l = (pos.left - bottom.left) * cfg::leftRaiseSign;
        const double r = (pos.right - bottom.right) * cfg::rightRaiseSign;
        const bool closed = valid && std::abs(l) <= cfg::closedTolerance &&
                                     std::abs(r) <= cfg::closedTolerance;
        const bool tracking = mode == Mode::liftIdle || mode == Mode::lifting ||
                              mode == Mode::closing || mode == Mode::stoppingLift;
        if (tracking && (!valid || std::abs(l - r) > cfg::maxMismatch ||
                         l < -cfg::closedTolerance || r < -cfg::closedTolerance))
            enter(Mode::fault, now);

        bool startClose = false;
        switch (mode) {
        case Mode::drive:
            if (up) enter(Mode::stoppingDrive, now);
            break;
        case Mode::stoppingDrive:
            if (!up) enter(Mode::drive, now);
            else if (elapsed >= cfg::stopMs) enter(Mode::engaging, now);
            break;
        case Mode::engaging:
            if (elapsed >= cfg::shiftMs) {
                // The shared motors also turn during driving. Sample only after shifting.
                bottom = pos;
                enter(!valid ? Mode::fault : up ? Mode::lifting : Mode::liftIdle, now);
            }
            break;
        case Mode::lifting:
            if (!up) enter(Mode::liftIdle, now);
            break;
        case Mode::liftIdle:
            if (elapsed < cfg::stopMs) break;
            if (up) enter(Mode::lifting, now);
            else if (closeRequested) {
                startClose = !closed;
                enter(closed ? Mode::stoppingLift : Mode::closing, now);
            }
            break;
        case Mode::closing:
            if (!closeRequested) enter(Mode::liftIdle, now);
            else if (elapsed >= cfg::closeTimeoutMs) enter(Mode::fault, now);
            else if (closed) enter(Mode::stoppingLift, now);
            break;
        case Mode::stoppingLift:
            // Stop all eight motors and verify both sides stay seated before shifting.
            if (!closeRequested) enter(Mode::liftIdle, now);
            else if (!closed) enter(Mode::fault, now);
            else if (elapsed >= cfg::stopMs) {
                closeRequested = false;
                enter(Mode::disengaging, now);
            }
            break;
        case Mode::disengaging:
            if (elapsed >= cfg::shiftMs) enter(Mode::drive, now);
            break;
        case Mode::fault:
            break; // Keep lift gear selected until a supported, fully closed restart.
        }
        const bool engaged = mode != Mode::drive && mode != Mode::stoppingDrive &&
                             mode != Mode::disengaging;
        return {mode, engaged, bottom, startClose};
    }
};
