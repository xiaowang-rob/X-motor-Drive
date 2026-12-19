#pragma once

// Test build only. Retain the production correction outside a running step.
enum { COMP_BASE, COMP_D1, COMP_D2, COMP_D3, COMP_D4, COMP_E1, COMP_E2, COMP_E3, COMP_E4 };
#define COMP_TRIAL_MAX_S 400e-9f
static const struct { float seconds, gain; } comp_trial[] = {
    {200e-9f, 1.0f/0.76f},
    {300e-9f, 1.0f/0.76f},
    {COMP_TRIAL_MAX_S, 1.0f/0.76f},
    {300e-9f, 1.0f/0.40f},
    // V3.7: E1 and E4 repeat D4 and D3 as controls.
    {300e-9f, 1.0f/0.40f},
    {350e-9f, 1.0f/0.50f},
    {COMP_TRIAL_MAX_S, 1.0f/0.55f},
    {COMP_TRIAL_MAX_S, 1.0f/0.76f},
};
