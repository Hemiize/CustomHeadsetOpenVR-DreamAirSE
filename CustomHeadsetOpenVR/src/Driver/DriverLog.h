// Modified by hemiize, December 2026. What changed and why is in README.md.
//============ Copyright (c) Valve Corporation, All rights reserved. ============
#pragma once

#include <string>
// define DRIVER_LOG_USE_STDOUT to build without OpenVR
#ifndef DRIVER_LOG_USE_STDOUT
#include <openvr_driver.h>
#endif

extern void DriverLog( const char *pchFormat, ... );
// stops all logging, for when SteamVR is closing
extern void CloseDriverLog();

extern void DebugDriverLog( const char *pchFormat, ... );

extern void DriverLogString( const char *buf );