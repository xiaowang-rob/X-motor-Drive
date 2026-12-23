// Forced into every C translation unit, including target-local definitions.
// Some bench switches use #ifdef, so defining them to zero is unsafe too.
#if defined(XDR_SC_USB_SETUP) || defined(XDR_SINCOS_CAPTURE) || defined(XDR_ANGLE_TRIAL) || defined(XDR_COMP_TRIAL) || defined(XDR_ENC_TRACE) || defined(XDR_IDLE_TRACE) || \
    defined(XDR_FIXED_PAIR) || defined(XDR_IQ_STEP) || defined(XDR_LOCKED_SWEEP) || defined(XDR_START_TRACE) || \
    defined(XDR_LOSS_TRIAL) || defined(XDR_PLL_TRIAL) || defined(XDR_POSITION_ACCEPTANCE) || \
    defined(XDR_PSIF_BENCH) || defined(XDR_PSIF_REPLAY) || defined(XDR_RIPPLE_CAPTURE) || \
    defined(XDR_RS_BENCH) || defined(XDR_SCAN_POINTS) || defined(XDR_SPEED_ACCEPTANCE) || \
    defined(XDR_MIT_ACCEPTANCE) || defined(XDR_STEP_FF) || defined(XDR_TRIGGER_TRIAL) || defined(XDR_DISCRETE_PI)
#error "Bench feature enabled in XDr-S production build"
#endif
