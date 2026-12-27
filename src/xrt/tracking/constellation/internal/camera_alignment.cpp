// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Learns how the side cameras really sit relative to the two front cameras.
 * @ingroup constellation
 */
#include "camera_alignment.h"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <array>
#include <cmath>
#include <cstdio>
#include <new>
#include <random>
#include <string>
#include <vector>

namespace {
using V2 = Eigen::Vector2d;
using V3 = Eigen::Vector3d;
using V6 = Eigen::Matrix<double, 6, 1>;
using M6 = Eigen::Matrix<double, 6, 6>;
using J23 = Eigen::Matrix<double, 2, 3>;
using J26 = Eigen::Matrix<double, 2, 6>;
using Pose = Eigen::Isometry3d;

constexpr double PI = 3.14159265358979323846;
//! Cameras 0 and 1 face forward and agree with each other. They are the reference for the others.
constexpr unsigned REFERENCE_CAMERAS = 2;
constexpr unsigned MAX_CAMERAS = CONSTELLATION_CONSTRAINED_MAX_VIEWS;
//! LEDs that each reference camera must see for a pose of its own accuracy.
constexpr unsigned MIN_REFERENCE_LEDS = 4;
constexpr double MAX_REFERENCE_RMS_PX = 0.5;
//! Kept observations per camera. New ones replace random old ones, so all hand positions stay represented.
constexpr size_t CAPACITY = 512;
constexpr size_t MIN_OBSERVATIONS = 200;
constexpr double MAX_ERROR_PX = 12;
constexpr double MAX_RMS_PX = 1;
constexpr double MAX_ROTATION_RAD = 3 * PI / 180;
constexpr double MAX_TRANSLATION_M = 0.006;
/* Plausible misalignment, and the pixel noise it is weighed against. The errors of LEDs in one exposure go together, so
 * the noise is far above that of a single LED. */
constexpr double ROTATION_STD_RAD = 1 * PI / 180;
constexpr double TRANSLATION_STD_M = 0.0015;
constexpr double OBSERVATION_STD_PX = 2;

struct Observation
{
	V3 x; //!< LED in the frame of the camera at its factory pose, according to the reference cameras.
	V2 pixel;
	camera_model camera;
};

Pose
from_pose(const xrt_pose &p)
{
	Pose r = Pose::Identity();
	r.linear() = Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
	                 .normalized()
	                 .toRotationMatrix();
	r.translation() = V3(p.position.x, p.position.y, p.position.z);
	return r;
}

xrt_pose
to_pose(const Pose &p)
{
	const Eigen::Quaterniond q = Eigen::Quaterniond(p.linear()).normalized();
	const V3 t = p.translation();
	return {{float(q.x()), float(q.y()), float(q.z()), float(q.w())}, {float(t.x()), float(t.y()), float(t.z())}};
}

V3
vec(const xrt_vec3 &v)
{
	return V3(v.x, v.y, v.z);
}

Pose
exp_pose(const V6 &v)
{
	Pose r = Pose::Identity();
	const double angle = v.head<3>().norm();
	if (angle > 0)
		r.linear() = Eigen::AngleAxisd(angle, v.head<3>() / angle).toRotationMatrix();
	r.translation() = v.tail<3>();
	return r;
}

bool
project(const camera_model &camera, const V3 &x, V2 &out)
{
	float u, v;
	if (!(x.z() > 0.02) || !camera_model_project(&camera, float(x.x()), float(x.y()), float(x.z()), &u, &v))
		return false;
	out = V2(u, v);
	return true;
}

//! Pixel and its derivative to the point.
bool
project(const camera_model &camera, const V3 &x, V2 &out, J23 &jacobian)
{
	constexpr double step = 1e-3;
	if (!project(camera, x, out))
		return false;
	for (int i = 0; i < 3; i++) {
		V2 ahead, back;
		if (!project(camera, x + step * V3::Unit(i), ahead) || !project(camera, x - step * V3::Unit(i), back))
			return false;
		jacobian.col(i) = (ahead - back) / (2 * step);
	}
	return true;
}

//! Derivative of a point to a small rotation about the origin and a translation, both applied after it.
Eigen::Matrix<double, 3, 6>
motion_jacobian(const V3 &x)
{
	Eigen::Matrix<double, 3, 6> j;
	j << 0, x.z(), -x.y(), 1, 0, 0, //
	    -x.z(), 0, x.x(), 0, 1, 0,  //
	    x.y(), -x.x(), 0, 0, 0, 1;
	return j;
}

double
robust_weight(const V2 &error)
{
	return 1 / (1 + error.squaredNorm());
}
} // namespace

struct constellation_camera_alignment
{
	struct Camera
	{
		//! From the frame of the camera at its factory pose to that of the real camera.
		V6 correction = V6::Zero();
		std::vector<Observation> observations;
		unsigned since_solve = 0;
	};
	std::array<Camera, MAX_CAMERAS> cameras;
	std::minstd_rand random;
	std::string path;

	void
	load()
	{
		FILE *file = path.empty() ? nullptr : std::fopen(path.c_str(), "r");
		if (file == nullptr)
			return;
		unsigned index;
		V6 v;
		while (std::fscanf(file, " camera %u: %lf %lf %lf deg %lf %lf %lf mm", &index, &v[0], &v[1], &v[2], &v[3],
		                   &v[4], &v[5]) == 7) {
			v.head<3>() *= PI / 180;
			v.tail<3>() *= 1e-3;
			if (index >= REFERENCE_CAMERAS && index < MAX_CAMERAS && plausible(v))
				cameras[index].correction = v;
		}
		std::fclose(file);
	}

	void
	save() const
	{
		bool learned = false;
		for (const Camera &c : cameras)
			learned |= c.observations.size() >= MIN_OBSERVATIONS;
		FILE *file = path.empty() || !learned ? nullptr : std::fopen(path.c_str(), "w");
		if (file == nullptr)
			return;
		for (unsigned i = REFERENCE_CAMERAS; i < MAX_CAMERAS; i++) {
			const V6 &v = cameras[i].correction;
			if (!v.isZero())
				std::fprintf(file, "camera %u: %.4f %.4f %.4f deg %.3f %.3f %.3f mm\n", i, v[0] * 180 / PI,
				             v[1] * 180 / PI, v[2] * 180 / PI, v[3] * 1e3, v[4] * 1e3, v[5] * 1e3);
		}
		std::fclose(file);
	}

	static bool
	plausible(const V6 &v)
	{
		return v.allFinite() && v.head<3>().norm() < MAX_ROTATION_RAD && v.tail<3>().norm() < MAX_TRANSLATION_M;
	}

	bool
	solve(Camera &c)
	{
		V6 v = c.correction;
		double weighted = 0, weights = 0;
		for (int iteration = 0; iteration < 5; iteration++) {
			const Pose current = exp_pose(v);
			M6 information = M6::Zero();
			V6 gradient = V6::Zero();
			weighted = weights = 0;
			for (const Observation &o : c.observations) {
				const V3 x = current * o.x;
				V2 pixel;
				J23 to_point;
				if (!project(o.camera, x, pixel, to_point))
					continue;
				const V2 error = o.pixel - pixel;
				const double w = robust_weight(error);
				// For small angles the rotation vectors add up.
				const J26 j = to_point * motion_jacobian(x - current.translation());
				information += w * j.transpose() * j;
				gradient += w * j.transpose() * error;
				weighted += w * error.squaredNorm();
				weights += w;
			}
			V6 prior;
			prior << V3::Constant(std::pow(OBSERVATION_STD_PX / ROTATION_STD_RAD, 2)),
			    V3::Constant(std::pow(OBSERVATION_STD_PX / TRANSLATION_STD_M, 2));
			information += prior.asDiagonal();
			gradient -= prior.cwiseProduct(v);
			const V6 change = information.ldlt().solve(gradient);
			if (!change.allFinite())
				return false;
			v += change;
			if (!plausible(v))
				return false;
		}
		if (weights < double(MIN_OBSERVATIONS) / 2 || std::sqrt(weighted / weights) > MAX_RMS_PX)
			return false;
		c.correction = v;
		return true;
	}
};

extern "C" struct constellation_camera_alignment *
constellation_camera_alignment_create(const char *path)
{
	auto *a = new (std::nothrow) constellation_camera_alignment;
	if (a != nullptr && path != nullptr) {
		a->path = path;
		a->load();
	}
	return a;
}

extern "C" void
constellation_camera_alignment_destroy(struct constellation_camera_alignment *a)
{
	if (a != nullptr)
		a->save();
	delete a;
}

extern "C" void
constellation_camera_alignment_apply(const struct constellation_camera_alignment *a,
                                     unsigned index,
                                     struct xrt_pose *P_frame_cam)
{
	if (a != nullptr && index < MAX_CAMERAS && !a->cameras[index].correction.isZero())
		*P_frame_cam = to_pose(from_pose(*P_frame_cam) * exp_pose(a->cameras[index].correction).inverse());
}

extern "C" bool
constellation_camera_alignment_get(const struct constellation_camera_alignment *a,
                                   unsigned index,
                                   struct xrt_vec3 *out_rotation_deg,
                                   struct xrt_vec3 *out_translation_mm)
{
	if (a == nullptr || index >= MAX_CAMERAS || a->cameras[index].correction.isZero())
		return false;
	const V6 &v = a->cameras[index].correction;
	const V3 r = v.head<3>() * 180 / PI, t = v.tail<3>() * 1e3;
	*out_rotation_deg = {float(r.x()), float(r.y()), float(r.z())};
	*out_translation_mm = {float(t.x()), float(t.y()), float(t.z())};
	return true;
}

extern "C" unsigned
constellation_camera_alignment_observe(struct constellation_camera_alignment *a,
                                       const struct t_constellation_led_model *model,
                                       const struct constellation_constrained_view *views,
                                       unsigned count,
                                       const struct constellation_constrained_result *result)
{
	if (a == nullptr)
		return 0;
	struct Seen
	{
		const constellation_constrained_view *view;
		V3 led;
		V2 pixel;
	};
	std::array<unsigned, REFERENCE_CAMERAS> leds{};
	std::vector<Seen> seen;
	for (unsigned i = 0; i < result->num_assignments; i++) {
		const auto &m = result->assignments[i];
		if (m.camera_index >= REFERENCE_CAMERAS)
			continue;
		for (unsigned k = 0; k < count; k++) {
			if (views[k].camera_index != m.camera_index)
				continue;
			const blob &b = views[k].observation->blobs[m.blob_index];
			seen.push_back({&views[k], vec(model->leds[m.led_index].pos), V2(b.x, b.y)});
			leds[m.camera_index]++;
		}
	}
	for (unsigned n : leds) {
		if (n < MIN_REFERENCE_LEDS)
			return 0;
	}

	// The pose according to the reference cameras alone.
	Pose world_model = from_pose(result->P_world_model);
	double squared = 0;
	for (int iteration = 0; iteration < 5; iteration++) {
		M6 information = M6::Identity() * 1e-6;
		V6 gradient = V6::Zero();
		squared = 0;
		for (const Seen &s : seen) {
			const Pose cam_world = from_pose(s.view->P_cam_world);
			const V3 arm = world_model.linear() * s.led;
			V2 pixel;
			J23 to_point;
			if (!project(*s.view->calib, cam_world * (arm + world_model.translation()), pixel, to_point))
				return 0;
			const J26 j = to_point * cam_world.linear() * motion_jacobian(arm);
			const V2 error = s.pixel - pixel;
			information += j.transpose() * j;
			gradient += j.transpose() * error;
			squared += error.squaredNorm();
		}
		const V6 change = information.ldlt().solve(gradient);
		if (!change.allFinite() || change.norm() > 0.2)
			return 0;
		world_model.linear() = exp_pose(change).linear() * world_model.linear();
		world_model.translation() += change.tail<3>();
	}
	if (std::sqrt(squared / double(seen.size())) > MAX_REFERENCE_RMS_PX)
		return 0;

	unsigned changed = 0;
	for (unsigned k = 0; k < count; k++) {
		const auto &view = views[k];
		if (view.camera_index < REFERENCE_CAMERAS || view.camera_index >= MAX_CAMERAS)
			continue;
		auto &camera = a->cameras[view.camera_index];
		const Pose cam_model = from_pose(view.P_cam_world) * world_model;
		const Pose to_factory = exp_pose(camera.correction).inverse();
		for (unsigned l = 0; l < model->num_leds; l++) {
			const V3 x = cam_model * vec(model->leds[l].pos);
			const V3 normal = cam_model.linear() * vec(model->leds[l].dir).normalized();
			V2 pixel;
			// LEDs at a grazing angle may be hidden or have their light displaced.
			if (normal.dot(-x.normalized()) < 0.5 || !project(*view.calib, x, pixel))
				continue;
			// Only a light that no other one could be mistaken for.
			double nearest = INFINITY, second = INFINITY;
			int found = -1;
			for (int b = 0; b < view.observation->num_blobs; b++) {
				const blob &o = view.observation->blobs[b];
				const double distance = (V2(o.x, o.y) - pixel).norm();
				if (distance < nearest) {
					second = nearest;
					nearest = distance;
					found = b;
				} else if (distance < second) {
					second = distance;
				}
			}
			if (found < 0 || nearest > MAX_ERROR_PX || second < 2 * nearest + 4)
				continue;
			const blob &o = view.observation->blobs[found];
			const Observation observation = {to_factory * x, V2(o.x, o.y), *view.calib};
			if (camera.observations.size() < CAPACITY)
				camera.observations.push_back(observation);
			else
				camera.observations[a->random() % CAPACITY] = observation;
			camera.since_solve++;
		}
		if (camera.observations.size() >= MIN_OBSERVATIONS && camera.since_solve >= camera.observations.size()) {
			camera.since_solve = 0;
			if (a->solve(camera))
				changed |= 1u << view.camera_index;
		}
	}
	return changed;
}
