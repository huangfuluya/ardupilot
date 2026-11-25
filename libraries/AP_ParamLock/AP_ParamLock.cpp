#include "AP_ParamLock.h"

// The factory password, in plaintext per design decision. CHANGE THESE
// SIX VALUES to your own password before release. The device boots
// locked unless PARL_C1..PARL_C6 are set to exactly these values. The
// parameter defaults are zero, so a fresh or erased board stays locked.
static const uint32_t expected_code[PARAMLOCK_NUM_CODE] = { 1001, 2002, 3003, 4004, 5005, 6006 };

const AP_Param::GroupInfo AP_ParamLock::var_info[] = {
    // @Param: C1
    // @DisplayName: Lock code 1
    // @Description: First value of the 6-part parameter lock code. When all six parts match the factory password the full parameter set is unlocked after the next reboot. Changing them away from the password re-locks the vehicle.
    // @Range: 0 2147483647
    // @User: Advanced
    AP_GROUPINFO("C1", 1, AP_ParamLock, _code[0], 0),

    // @Param: C2
    // @DisplayName: Lock code 2
    // @Description: Second value of the 6-part parameter lock code.
    // @Range: 0 2147483647
    // @User: Advanced
    AP_GROUPINFO("C2", 2, AP_ParamLock, _code[1], 0),

    // @Param: C3
    // @DisplayName: Lock code 3
    // @Description: Third value of the 6-part parameter lock code.
    // @Range: 0 2147483647
    // @User: Advanced
    AP_GROUPINFO("C3", 3, AP_ParamLock, _code[2], 0),

    // @Param: C4
    // @DisplayName: Lock code 4
    // @Description: Fourth value of the 6-part parameter lock code.
    // @Range: 0 2147483647
    // @User: Advanced
    AP_GROUPINFO("C4", 4, AP_ParamLock, _code[3], 0),

    // @Param: C5
    // @DisplayName: Lock code 5
    // @Description: Fifth value of the 6-part parameter lock code.
    // @Range: 0 2147483647
    // @User: Advanced
    AP_GROUPINFO("C5", 5, AP_ParamLock, _code[4], 0),

    // @Param: C6
    // @DisplayName: Lock code 6
    // @Description: Sixth value of the 6-part parameter lock code.
    // @Range: 0 2147483647
    // @User: Advanced
    AP_GROUPINFO("C6", 6, AP_ParamLock, _code[5], 0),

    AP_GROUPEND
};

void AP_ParamLock::init(void)
{
    bool matched = true;
    for (uint8_t i=0; i<PARAMLOCK_NUM_CODE; i++) {
        if ((uint32_t)_code[i].get() != expected_code[i]) {
            matched = false;
            break;
        }
    }
    // register the lock group and lock the parameter set unless the
    // code matches
    AP_Param::set_param_lock(var_info, !matched);
}
