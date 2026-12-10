#pragma once
// Warnings for the game maker. Fusion shows nothing when an extension is given something it cannot use (an object
// with no instances, a layer that does not exist, a value out of range), so the extension says so itself:
//
//  - the latest warning is shown in Fusion's debugger, under this object ("Last warning"),
//  - every warning also goes to the debugger output (Windows: OutputDebugString, seen in Visual Studio or DebugView),
//  - the same warning is passed on at most MaxRepeats times, so one that happens every frame cannot flood anything.
//
// Nothing is ever written to disk. C++ exceptions inside the extension are caught by FP_TRY / FP_CATCH and become
// warnings too, instead of taking the game down.

#include <string>
#include <cstdio>
#include <cstdarg>
#include <exception>
#include <unordered_map>

namespace FlowLog
{
	class Log
	{
	public:
		static Log& Get() { static Log l; return l; }

		static constexpr int MaxRepeats = 5; // how often one warning is passed on before it is silenced

		// `key` names the place in the code (a string literal): the same key is passed on MaxRepeats times at most.
		void Warn(const char* key, const char* fmt, va_list args)
		{
			int& n = repeats[key];
			if (n >= MaxRepeats) return;
			++n;
			char msg[512];
			std::vsnprintf(msg, sizeof msg, fmt, args);
			last = msg;
			if (n == MaxRepeats) last += " (this warning is not shown again)";
			++count;
#ifdef _WIN32
			OutputDebugStringA(("Directional pathfinder: " + last + "\n").c_str());
#endif
		}

		const std::string& Last() const { return last; } // the latest warning ("" if there was none)
		int Count() const { return count; }               // warnings passed on so far

	private:
		std::string last;
		int count = 0;
		std::unordered_map<const char*, int> repeats;
	};

#if defined(__GNUC__) || defined(__clang__)
	__attribute__((format(printf, 2, 3))) // the compiler checks the arguments against the format
#endif
	inline void Warn(const char* key, const char* fmt, ...)
	{
		va_list args;
		va_start(args, fmt);
		Log::Get().Warn(key, fmt, args);
		va_end(args);
	}
}

// Wrap the body of an action, condition or expression: a C++ exception becomes a warning and the call returns
// `fallback` (nothing, for FP_CATCH_VOID).
#define FP_TRY try {
#define FP_CATCH(tag, fallback) \
	} catch (const std::exception& ex) { FlowLog::Warn(tag, "%s: C++ exception: %s", tag, ex.what()); return fallback; } \
	catch (...) { FlowLog::Warn(tag, "%s: unknown C++ exception", tag); return fallback; }
#define FP_CATCH_VOID(tag) \
	} catch (const std::exception& ex) { FlowLog::Warn(tag, "%s: C++ exception: %s", tag, ex.what()); } \
	catch (...) { FlowLog::Warn(tag, "%s: unknown C++ exception", tag); }
