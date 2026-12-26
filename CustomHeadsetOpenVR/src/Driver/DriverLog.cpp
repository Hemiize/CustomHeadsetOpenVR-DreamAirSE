// Modified by hemiize, December 2026. What changed and why is in README.md.
//============ Copyright (c) Valve Corporation, All rights reserved. ============
#include "DriverLog.h"

#include <stdarg.h>
#include <stdio.h>
#include <mutex>
#include <shared_mutex>

#if !defined( WIN32 )
#define vsnprintf_s vsnprintf
#endif

#ifdef _WIN32
#include "windows.h"
#endif

// SteamVR's log goes away when the driver is cleaned up, but some background threads run until the process ends.
static std::shared_mutex logLock;
static bool logClosed = false;

void CloseDriverLog(){
	std::unique_lock<std::shared_mutex> lock(logLock);
	logClosed = true;
}

void DriverLogString( const char *buf ){
	std::shared_lock<std::shared_mutex> lock(logLock);
	if(logClosed){
		return;
	}
	#ifdef DRIVER_LOG_USE_STDOUT
	// standalone build without OpenVR, write straight to stdout
	printf( "%s\n", buf );
	fflush( stdout );
	#else
	if(vr::VRDriverContext() != nullptr){
		vr::VRDriverLog()->Log( buf );
	}else{
		#ifdef _WIN32
		// If there is not driver context output for a debugger
		OutputDebugStringA( buf );
		OutputDebugStringA( "\n" );
		#endif
	}
	#endif
}

static void DriverLogVarArgs( const char *pMsgFormat, va_list args )
{
	char buf[ 1024 ];
	vsnprintf_s( buf, sizeof( buf ), pMsgFormat, args );
	
	DriverLogString( buf );
}


void DriverLog( const char *pMsgFormat, ... )
{
	va_list args;
	va_start( args, pMsgFormat );

	DriverLogVarArgs( pMsgFormat, args );

	va_end( args );
}


void DebugDriverLog( const char *pMsgFormat, ... )
{
#ifdef _DEBUG
	va_list args;
	va_start( args, pMsgFormat );

	DriverLogVarArgs( pMsgFormat, args );

	va_end( args );
#endif
}
