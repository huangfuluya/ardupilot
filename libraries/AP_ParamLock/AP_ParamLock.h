#pragma once

#include <AP_Param/AP_Param.h>

/// AP_ParamLock
///
/// Provides a "parameter password" lock. The PARL_C1..PARL_C6 parameters
/// are always visible. On boot, if all six exactly match the factory
/// password compiled into the firmware, all parameters are visible.
/// Otherwise the device stays locked and only PARL_C1..PARL_C6 are
/// visible to GCS listing/reads/writes, logging, MAVFTP @PARAM and OSD
/// parameter menus. Internal library parameter lookups are not affected.
///
/// The lock is stateless: locked is equivalent to "stored code does not
/// match". Note that changing PARL_C1..C6 away from the password while
/// unlocked therefore re-locks the device on the next reboot.
#define PARAMLOCK_NUM_CODE 6

class AP_ParamLock
{
public:
    // evaluates the code and installs the lock in AP_Param. Must be
    // called after parameters have been loaded (vehicle
    // load_parameters(), after AP_Param::load_all())
    void init();

    static const struct AP_Param::GroupInfo var_info[];

private:
    AP_Int32 _code[PARAMLOCK_NUM_CODE];
};
