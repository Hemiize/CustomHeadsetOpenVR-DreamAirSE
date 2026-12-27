// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
// Runs a logged session (poses.bin) through the driver's own code up to PoseFilter and writes what it gets, for fit_filter.py.
#include "../CustomHeadsetOpenVR/src/Helpers/PoseJumpSmoother.h"
#include "../CustomHeadsetOpenVR/src/Helpers/PosePause.h"
#include "../CustomHeadsetOpenVR/src/Helpers/PoseTurnRate.h"
#include "../CustomHeadsetOpenVR/src/Helpers/PoseVelocity.h"
#include "../CustomHeadsetOpenVR/src/Helpers/PoseVelocityOffset.h"
#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>

void DriverLog(const char*, ...) {}

#pragma pack(push, 1)
struct Pose {
	float flags, orientation[4], position[3], turnRate[3], velocity[3];
};
struct Row {
	double time;
	Pose devices[3];
};
struct Result {
	float position[3], orientation[4], velocity[3], turnRate[3], jump[3];
	float isUsable; // whether the turn rate is known to be right
	float flags; // as reported, + 8 if the rotation has jumped, -1 without a pose
};
#pragma pack(pop)

int main(int argc, char** argv) {
	if (argc < 3) {
		printf("filter_input <poses.bin> <folder for the results>\n");
		return 1;
	}
	std::vector<Row> rows;
	FILE* file = fopen(argv[1], "rb");
	if (!file) {
		printf("can't open %s\n", argv[1]);
		return 1;
	}
	_fseeki64(file, 0, SEEK_END);
	rows.resize(_ftelli64(file) / sizeof(Row));
	rewind(file);
	fread(rows.data(), sizeof(Row), rows.size(), file);
	fclose(file);

	const char* const names[] = { "head", "left", "right" };
	for (int device = 0; device < 3; device++) {
		const bool isHead = device == 0;
		PoseVelocity poseVelocity("", isHead ? PoseVelocity::head : PoseVelocity::hand);
		PoseTurnRate turnRate("");
		PoseVelocityOffset velocityOffset;
		PoseJumpSmoother jumpSmoother("");
		PosePause posePause;
		file = fopen((std::string(argv[2]) + "\\" + names[device] + ".bin").c_str(), "wb");
		if (!file) {
			printf("can't write to %s\n", argv[2]);
			return 1;
		}
		for (const Row& row : rows) {
			Pose pose = row.devices[device];
			const double now = row.time;
			const float(&q)[4] = pose.orientation;
			Result result = {};
			if (pose.flags == 0 || q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3] < 0.5f) {
				poseVelocity.Reset();
				turnRate.Reset();
				jumpSmoother.Reset();
				posePause.Reset();
				result.flags = -1;
				fwrite(&result, sizeof(result), 1, file);
				continue;
			}
			if (!isHead) {
				if (poseVelocity.ReportsVelocity()) {
					posePause.Update(now, pose.position, pose.orientation, pose.velocity, turnRate.current);
				} else {
					posePause.Reset();
				}
			}
			turnRate.Update(now, pose.orientation, pose.turnRate);
			if (isHead) {
				velocityOffset.Update(now, pose.position, pose.orientation, turnRate.current, pose.velocity);
			}
			poseVelocity.Update(now, now, pose.position, pose.velocity);
			result.flags = pose.flags;
			if (!isHead) {
				DirectX::XMVECTOR position = DirectX::XMVectorSet(pose.position[0], pose.position[1], pose.position[2], 0);
				DirectX::XMVECTOR rotation = DirectX::XMVectorSet(q[0], q[1], q[2], q[3]);
				jumpSmoother.Update(now, now, position, rotation, poseVelocity.jump);
				result.flags += jumpSmoother.rotationJumped ? 8 : 0;
			}
			const float length = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
			for (int i = 0; i < 4; i++) {
				result.orientation[i] = q[i] / length;
			}
			for (int i = 0; i < 3; i++) {
				result.position[i] = pose.position[i];
				result.velocity[i] = pose.velocity[i];
				result.turnRate[i] = (float)turnRate.current[i];
				result.jump[i] = (float)poseVelocity.jump[i];
			}
			result.isUsable = turnRate.sensorShare == 1;
			fwrite(&result, sizeof(result), 1, file);
		}
		fclose(file);
	}
	printf("%zu rows\n", rows.size());
	return 0;
}
