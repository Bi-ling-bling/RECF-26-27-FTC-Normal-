#include "pto.hpp"
#include <cassert>
#include <cstdio>

constexpr auto stop = cfg::stopMs;
constexpr auto shift = cfg::shiftMs;
constexpr auto ready = stop + shift;
constexpr auto release = ready + 500;
constexpr auto returnTime = release + stop;

// Drive travel before the shift gives each motor a different encoder origin.
constexpr Positions bottom{1234, -987};
constexpr Positions at(double left, double right) {
    return {bottom.left + left * cfg::leftRaiseSign,
            bottom.right + right * cfg::rightRaiseSign};
}
constexpr Positions raised = at(300, 300);

void expect(Output out, Mode mode, bool valve, bool start = false) {
    assert(out.mode == mode);
    assert(out.valve == valve);
    assert(out.startClose == start);
}

Pto raiseLift() {
    Pto p;
    expect(p.update(0, true, false, {}), Mode::stoppingDrive, false);
    expect(p.update(stop - 1, true, false, {}), Mode::stoppingDrive, false);
    expect(p.update(stop, true, false, {}), Mode::engaging, true);
    expect(p.update(ready - 1, true, false, {}), Mode::engaging, true);
    expect(p.update(ready, true, false, bottom), Mode::lifting, true);
    expect(p.update(release - 10, true, false, raised), Mode::lifting, true);
    return p;
}

Pto startClose() {
    Pto p = raiseLift();
    // R2 may be released before the direction-change pause ends.
    expect(p.update(release, false, true, raised), Mode::liftIdle, true);
    expect(p.update(returnTime - 1, false, false, raised), Mode::liftIdle, true);
    auto out = p.update(returnTime, false, false, raised);
    expect(out, Mode::closing, true, true);
    assert(out.target.left == bottom.left && out.target.right == bottom.right);
    return p;
}

int main() {
    Pto p = raiseLift();
    expect(p.update(release, false, false, raised), Mode::liftIdle, true);
    expect(p.update(release + 60000, false, false, raised), Mode::liftIdle, true);
    expect(p.update(release + 60010, false, true, raised), Mode::closing, true, true);
    expect(p.update(release + 60020, false, true, at(200, 200)), Mode::closing, true);
    expect(p.update(release + 61000, false, false, at(0, 10)), Mode::closing, true);
    const auto seated = release + 61010;
    expect(p.update(seated, false, false, bottom), Mode::stoppingLift, true);
    expect(p.update(seated + stop - 1, false, false, bottom), Mode::stoppingLift, true);
    expect(p.update(seated + stop, false, false, bottom), Mode::disengaging, false);
    expect(p.update(seated + ready - 1, false, false, bottom), Mode::disengaging, false);
    expect(p.update(seated + ready, false, false, bottom), Mode::drive, false);
    expect(p.update(seated + ready + 10, false, true, {}), Mode::drive, false);

    Pto cancel = startClose();
    expect(cancel.update(returnTime + 10, false, true, raised), Mode::liftIdle, true);
    expect(cancel.update(returnTime + stop + 20, false, false, raised), Mode::liftIdle, true);
    Pto disconnected = startClose();
    expect(disconnected.update(returnTime + 10, false, false, raised, false), Mode::liftIdle, true);
    expect(disconnected.update(returnTime + 500, false, true, raised), Mode::liftIdle, true);
    Pto both = startClose();
    expect(both.update(returnTime + 10, true, true, raised), Mode::liftIdle, true);
    Pto reverse = startClose();
    expect(reverse.update(returnTime + 10, true, false, raised), Mode::liftIdle, true);
    expect(reverse.update(returnTime + 10 + stop, true, false, raised), Mode::lifting, true);

    Pto timeout = startClose();
    expect(timeout.update(returnTime + cfg::closeTimeoutMs, false, false, raised), Mode::fault, true);
    expect(timeout.update(returnTime + cfg::closeTimeoutMs + 10, false, true, bottom), Mode::fault, true);
    Pto drift = startClose();
    expect(drift.update(returnTime + 10, false, false, bottom), Mode::stoppingLift, true);
    expect(drift.update(returnTime + 10 + stop, false, false, at(10, 10)), Mode::fault, true);
    Pto mismatch = startClose();
    expect(mismatch.update(returnTime + 10, false, false, at(0, 200)), Mode::fault, true);
    Pto missing = startClose();
    expect(missing.update(returnTime + 10, false, false, {INFINITY, 0}), Mode::fault, true);

    Pto shortTap;
    shortTap.update(0, true, false, {});
    expect(shortTap.update(stop - 1, false, false, {}), Mode::drive, false);
    Pto wrap;
    wrap.update(UINT32_MAX - stop + 1, true, false, {});
    expect(wrap.update(0, true, false, {}), Mode::engaging, true);
    expect(wrap.update(shift, false, false, bottom), Mode::liftIdle, true);
    expect(wrap.update(shift + stop, false, true, bottom), Mode::stoppingLift, true);
    std::puts("PTO tests passed");
}
