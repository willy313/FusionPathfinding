#pragma once

// Do not move XXXEXT after #include of DarkEdif.h!
// #define TGFEXT	// TGF2, Fusion 2.x Std, Fusion 2.x Dev
#define MMFEXT		// Fusion 2.x, Fusion 2.x Dev
// #define PROEXT	// Fusion 2.x Dev only

// Windows-only: exposes Fusion runtime internals (collision mask test, object display rectangles)
#ifdef _WIN32
#ifndef FUSION_INTERNAL_ACCESS
#define FUSION_INTERNAL_ACCESS
#endif
#endif

#include "DarkEdif.hpp"

#pragma pack (push, 1)
// Binary block used in Fusion editor and saved in the MFA/CCN/EXE files
struct EDITDATA final
{
	NO_DEFAULT_CTORS_OR_DTORS(EDITDATA);
	// Header - required, must be first variable in EDITDATA
	extHeader eHeader;

	// Object size in Fusion editor
	DarkEdif::Size objSize;

	// Keep Properties variable last; its size varies.
	DarkEdif::Properties Props;
};
#pragma pack (pop)

#include "Extension.hpp"
#include "ObjectGeometry.hpp"
#include "Logger.hpp"
