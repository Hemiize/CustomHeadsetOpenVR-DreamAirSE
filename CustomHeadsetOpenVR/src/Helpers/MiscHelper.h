// Modified by hemiize, December 2026. What changed and why is in README.md.
#pragma once

#include <string>
#include <map>
#include <mutex>
#include <thread>
#include <functional>

// Compares two version strings and returns true if 'latest' is newer than 'current'.
// Handles optional leading 'v'/'V' prefix, numeric and alphanumeric parts separated by '.' or '-'.
bool IsNewVersion(const std::string& current, const std::string& latest);

// Looks up the DisplayVersion from the Windows registry Uninstall keys for a program matching displayName.
// The name must either be contained in (or within a Levenshtein distance of 2 from) the installed
// program's DisplayName. Searches both 32-bit and 64-bit registry views. Returns empty string if not found.
std::string GetInstalledProgramVersion(const std::string& displayName);

// Computes the Levenshtein edit distance between two strings: the minimum
// number of single-character insertions, deletions, or substitutions needed
// to transform 'a' into 'b'. Case-sensitive.
int LevenshteinDistance(const std::string& a, const std::string& b);

// Cross-platform sleep helper
static inline void SleepMs(int ms) {
	std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

// Cross-platform dynamic library loading
void* LibOpen(const std::string& path);
void LibClose(void* handle);
void* LibAddress(void* handle, const std::string& name);

// Called once per frame from the device provider as a general hook for periodic tasks.
void MiscHelperRunFrame();
bool RegisterGlobalHotkey(int vkCode, std::function<void()> callback);
void UnregisterGlobalHotkey(int vkCode);

// A lock guard that uses the shared lock on a std::shared_mutex
// This also avoids locking more than once per thread, which can result in deadlocks once non-shared locks are called. This can happen because a thread can be shared locked, and then when another thread requests the exclusive lock, the second shared lock within a thread will be blocked. Therefore, the first lock never gets freed. By preventing more than one lock per thread, this problem is mitigated.
template<typename MutexType>
class shared_lock_guard { // match c++ std style for definition, maybe some day this can be removed in favor of one in std::
	// How often the current thread holds each mutex. Only this thread uses it, so counting needs no lock of its own.
	struct Held {
		MutexType* mutex;
		int count;
	};
	static constexpr int maxHeld = 8;
	static inline thread_local Held held[maxHeld] = {};

	MutexType& _mutex;
	Held* entry = nullptr;

public:
	explicit inline shared_lock_guard(MutexType& mutex) : _mutex(mutex) {
		for(Held& candidate : held){
			if(candidate.count > 0 && candidate.mutex == &mutex){
				candidate.count++;
				entry = &candidate;
				return;
			}
		}
		_mutex.lock_shared();
		for(Held& candidate : held){
			if(candidate.count == 0){
				candidate = {&mutex, 1};
				entry = &candidate;
				return;
			}
		}
	}
	inline ~shared_lock_guard() {
		// Without an entry this guard locked on its own, because the thread holds more mutexes than can be counted.
		if(!entry || --entry->count == 0){
			_mutex.unlock_shared();
		}
	}
	shared_lock_guard(const shared_lock_guard&) = delete;
	shared_lock_guard& operator=(const shared_lock_guard&) = delete;
};
