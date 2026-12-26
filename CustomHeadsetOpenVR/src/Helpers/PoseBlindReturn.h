// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
#pragma once
#include "../Driver/DriverLog.h"
#include <algorithm>
#include <cmath>
#include <deque>

// Brings a controller back to where the cameras last saw it.
//
// When the cameras lose a controller, Pimax still reports it as tracked. It goes on moving it for about half a second by its
// motion sensors alone, stops it wherever that led, and snaps it to the hand once it is found again. In recordings of a Dream
// Air SE the place it was lost at was usually much closer to the one it was found at than the place where it had stopped.
//
// The cameras give themselves away: every 24 to 48 ms they move the pose by a bit that its velocity doesn't explain. Without
// those steps a controller is moved by its sensors alone. That is normal for up to a quarter of a second.
class PoseBlindReturn {
public:
	explicit PoseBlindReturn(const char* name) : name(name) {
	}

	void Reset() {
		*this = PoseBlindReturn(name, lastLog);
	}

	// tracked and moving are what the runtime reports, for the given time. position and velocity are what would be shown, and
	// are replaced.
	void Update(double time, const double (&tracked)[3], const double (&moving)[3], double (&position)[3], double (&velocity)[3]) {
		const double dt = hasLast ? time - lastTime : 0;
		double step = 0;
		if (dt > 0 && dt < longestStep) {
			for (int i = 0; i < 3; i++) {
				const double unexplained = tracked[i] - last[i] - (moving[i] + lastMoving[i]) / 2 * dt;
				step += unexplained * unexplained;
			}
			step = std::sqrt(step);
		}
		if (dt < 0 || dt > 1) {
			Reset(); // another clock or a long pause
		}
		const bool isFirst = !hasLast;
		hasLast = true;
		lastTime = time;
		std::copy_n(tracked, 3, last);
		std::copy_n(moving, 3, lastMoving);
		if (isFirst) {
			See(time, tracked);
			return;
		}

		// When Pimax stops a lost controller, that makes a few steps in quick succession. Those count as one.
		if (step > smallStep && (steps.empty() || time - steps.back() > stepDistance)) {
			steps.push_back(time);
		}
		while (!steps.empty() && time - steps.front() > window) {
			steps.pop_front();
		}

		if (isReturning) {
			if (step > jump || StepsSince(time - backWindow) >= backSteps) {
				isReturning = false;
				See(time, tracked);
			}
		} else {
			if (step > clearStep) {
				if (time - lastClear < clearWindow || step > jump) {
					See(time, tracked);
					clear.push_back(time);
					if (clear.size() > clearSteps) {
						clear.pop_front();
					}
				}
				lastClear = time;
			}
			// Another runtime may track without such steps. Then there is no telling.
			const bool hadCameras = clear.size() == clearSteps && clear.back() - clear.front() < 1;
			if (hadCameras && time - seenTime > normalGap && steps.size() < seenSteps) {
				isReturning = true;
				returnTime = time;
				isCounted = false;
			}
		}

		if (isReturning) {
			const double x = (std::min)((time - returnTime) / returnDuration, 1.0);
			const double keep = 1 - x * x * (3 - 2 * x);
			for (int i = 0; i < 3; i++) {
				offset[i] = (keep - 1) * (tracked[i] - seen[i]);
				rate[i] = 0;
				velocity[i] *= keep;
			}
			Count(time);
		} else {
			// The same glide as after a tracking jump, which usually ends this. Both together lead straight to the hand.
			constexpr double pull = 2 / glideTime;
			const double glided = (std::min)((std::max)(dt, 0.0), 0.1);
			const double keep = std::exp(-glided * pull);
			for (int i = 0; i < 3; i++) {
				const double push = rate[i] + offset[i] * pull;
				offset[i] = (offset[i] + push * glided) * keep;
				rate[i] = (rate[i] - push * pull * glided) * keep;
			}
		}
		for (int i = 0; i < 3; i++) {
			position[i] += offset[i];
		}
	}

	bool IsReturning() const {
		return isReturning;
	}

private:
	PoseBlindReturn(const char* name, double lastLog) : name(name), lastLog(lastLog) {
	}

	static constexpr double smallStep = 0.0002; // meters, the sensors alone stay around 0.00002
	static constexpr double clearStep = 0.001;
	static constexpr double jump = 0.03; // it was found somewhere else
	static constexpr double stepDistance = 0.012; // seconds, less than between two camera pictures
	static constexpr double longestStep = 0.02;
	static constexpr double window = 0.3;
	static constexpr size_t seenSteps = 5; // in that window, usually it is 7 to 12, and up to 3 without the cameras
	static constexpr double clearWindow = 0.1;
	static constexpr size_t clearSteps = 8; // within a second
	static constexpr double normalGap = 0.3; // seconds
	static constexpr double returnDuration = 0.4;
	static constexpr double backWindow = 0.15;
	static constexpr size_t backSteps = 3;
	static constexpr double glideTime = 0.08; // as in PoseJumpSmoother
	static constexpr double worthCounting = 0.02; // meters
	static constexpr double logInterval = 60;

	void See(double time, const double (&tracked)[3]) {
		seenTime = time;
		std::copy_n(tracked, 3, seen);
	}

	size_t StepsSince(double time) const {
		return std::count_if(steps.begin(), steps.end(), [time](double step) { return step > time; });
	}

	// A controller that lies still has no camera steps either. Only count when there is something to bring back.
	void Count(double time) {
		if (isCounted || std::hypot(std::hypot(offset[0], offset[1]), offset[2]) < worthCounting) {
			return;
		}
		isCounted = true;
		returns++;
		if (time - lastLog > logInterval || time < lastLog) { // the clock starts over when Pimax restarts
			DriverLog("Lost sight of %s, returning it to where the cameras last saw it (%d since the last message)", name, returns);
			lastLog = time;
			returns = 0;
		}
	}

	const char* name;
	double lastLog = -logInterval;
	int returns = 0;
	bool hasLast = false;
	double lastTime = 0;
	double last[3] = {};
	double lastMoving[3] = {};
	std::deque<double> steps; // times of the camera steps in the window
	std::deque<double> clear; // times of the last ones that were clearly from a camera
	double lastClear = -1;
	double seenTime = 0;
	double seen[3] = {}; // where the cameras last saw it
	bool isReturning = false;
	double returnTime = 0;
	bool isCounted = false;
	double offset[3] = {};
	double rate[3] = {}; // of the offset
};
