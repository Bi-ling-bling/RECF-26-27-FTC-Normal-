#include "claw.hpp"
#include <cassert>
#include <cstdio>

int main() {
    ClawControl claw;
    assert(claw.update(true, 1) == 0);
    assert(claw.update(true, 0) == 0);
    assert(claw.update(true, 1) == cfg::clawPower);
    assert(claw.update(true, 1) == cfg::clawPower);
    assert(claw.update(true, 0) == 0);
    assert(claw.update(true, 1) == cfg::clawPower);
    assert(claw.update(false, 1) == 0);
    assert(claw.update(true, 1) == 0);
    assert(claw.update(true, 0) == 0);
    assert(claw.update(true, 1) == cfg::clawPower);
    assert(claw.update(true, 999) == 0);
    assert(claw.update(true, 1) == 0);
    std::puts("Claw tests passed");
}
