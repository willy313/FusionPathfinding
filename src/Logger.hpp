#pragma once
// Warnings for the game maker. Fusion shows nothing when an extension is given something it cannot use (an object
// with no instances, a layer that does not exist, a value out of range), so the extension says so itself:
//
//  - the latest warning is shown in Fusion's debugger, under this object ("Last warning"),
//  - every warning also goes to the runtime's debug output (Log::output, set to FusionRuntime::DebugOutput),
//  - the same warning is passed on at most MaxRepeats times, so one that happens every frame cannot flood anything
//    (counted afresh when a pathfinder object is created, so after a restart of the frame it is given again),
//  - the latest MaxKept warnings are kept, so each pathfinder object can trigger "On warning" once for every one of
//    them (Next), from its own frame handler.
//
// Nothing is ever written to disk. C++ exceptions inside the extension are caught by FP_TRY / FP_CATCH and become
// warnings too, instead of taking the game down.

#include <string>
#include <cstdio>
#include <cstdarg>
#include <exception>
#include <unordered_map>
#include <deque>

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
			kept.push_back(last);
			if (kept.size() > MaxKept) kept.pop_front();
			if (output) output(last.c_str());
		}
		void (*output)(const char* warning) = nullptr; // where each warning goes as well (null = nowhere)

		// Lets warnings that were silenced through again.
		void ForgetRepeats() { repeats.clear(); }

		const std::string& Last() const { return last; } // the latest warning ("" if there was none)
		int Count() const { return count; }               // warnings passed on so far

		static constexpr std::size_t MaxKept = 64; // how many of the latest warnings Next can still give
		// The warning that came after the first `seen` ones, and moves `seen` on past it. False if there is none yet.
		// (If more than MaxKept came since, the ones in between are skipped.) Start `seen` at Count().
		bool Next(int& seen, std::string& out) const
		{
			if (seen >= count) return false;
			const int oldest = count - (int)kept.size(); // the number of warnings before the oldest one kept
			if (seen < oldest) seen = oldest;
			out = kept[(std::size_t)(seen - oldest)];
			++seen;
			return true;
		}

	private:
		std::string last;
		std::deque<std::string> kept; // the latest MaxKept warnings, oldest first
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
