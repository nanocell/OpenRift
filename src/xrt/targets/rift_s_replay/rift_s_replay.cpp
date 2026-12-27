// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Runs a recording of the headset's cameras through head tracking again, with other settings.
 *
 * It loads the basalt.dll next to it, as the driver does, and gives it the recorded pictures one at a time. Nothing is
 * left out because the computer is slow, so the same settings give the same poses each time.
 */
#include "rift_s_replay_measures.hpp"

#include "tracking/t_tracking.h"
#include "tracking/t_vit_loader.h"

#include "os/os_time.h" // windows.h

#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>

using namespace rift_s::replay;

namespace {

const char *const kHelp = R"(Runs a recording of the Rift S cameras through head tracking again.

  RiftS-Replay [recording] --info            What is in it, and how well tracking worked when it was made
  RiftS-Replay [recording] --group 1 ...     Tries a group of settings, see below. Several numbers are possible
  RiftS-Replay [recording] --set "..."       Tries these settings, for example --set "vio_max_kfs=10 masks=none"
  RiftS-Replay [recording] --file FILE       Tries the settings in a text file, one try on each line
  RiftS-Replay [recording] --fit             Works out where the cameras are, and counts the matches that the limit drops

  --repeat N    Each try N times (3)
  --jobs N      N tries at the same time (1). The times per picture are only right with 1
  --out FOLDER  For the results. Otherwise %LOCALAPPDATA%\monado\replays\<recording>
  --lenses FILE The headset's exact lenses, for a recording without them. A line for each camera:
                camera k1 k2 k3 k4 k5 k6 p1 p2. Without it the simplified lenses of the recording are used
  --profile     Also shows where the time for a picture goes, in ms
  --points      Also writes the poses and points of each try to NN-N.bin, in the form of a recording without
                pictures
  --fps N       Waits between the pictures as the headset does, instead of working as fast as possible

[recording] is a folder in %LOCALAPPDATA%\monado\recordings. Without it the newest one is used.
With --info it can also be a file without pictures, such as rift-s-head-tracking.bin that the driver always writes.

Settings of head tracking are those of Basalt, such as optical_flow_detection_grid_size=40. And these:
  masks=recorded|none|controllers|forearms   What head tracking must not look at. forearms means both
  time=2                                     The pictures are this many ms later than the headset says
  calibration=FILE                           Cameras from a file that --fit wrote
  sensor=-5,20,-25                           The motion sensor this many mm from where the recording puts it
  cameras=1,2                                Only these from that file, the others as the factory measured them
  lens=simple                                The simplified lenses, although the exact ones are known
  threads=4                                  At most this many
  library=FILE                               Another basalt.dll
BASALT_OPTIONS and BASALT_KEEP_KF in the environment are used in every try, as the driver does.

Groups, all with today's settings for comparison:
  1 today's settings, 5 times   2 masks   3 search for points   4 limit for matches   5 time of the pictures
  6 reference pictures   7 weights   8 cameras from the last --fit
  9 without the correction of single points that version 34 has
)";

const std::map<int, std::vector<std::string>> kGroups = {
    {1, {""}},
    {2, {"masks=none", "masks=controllers", "masks=forearms"}},
    {3,
     {"optical_flow_detection_grid_size=40", "optical_flow_detection_grid_size=32",
      "optical_flow_detection_num_points_cell=2", "optical_flow_detection_min_threshold=8",
      "optical_flow_detection_min_threshold=12"}},
    {4, {"optical_flow_epipolar_error=0.01", "optical_flow_epipolar_error=0.015"}},
    {5, {"time=-4", "time=-2", "time=2", "time=4"}},
    {6,
     {"vio_min_frames_after_kf=10", "vio_min_frames_after_kf=15", "vio_new_kf_keypoints_thresh=0.5", "vio_max_states=5",
      "vio_max_kfs=10", "vio_keep_kf_ratio=0.5", "vio_keep_kf_ratio=0.7"}},
    {7,
     {"vio_obs_std_dev=1.0", "vio_obs_std_dev=1.5", "vio_obs_huber_thresh=0.5",
      "vio_obs_std_dev=1.0 vio_obs_huber_thresh=0.5", "vio_obs_std_dev=1.5 vio_obs_huber_thresh=0.5"}},
    {8, {"calibration=FIT cameras=1", "calibration=FIT", "calibration=FIT optical_flow_epipolar_error=0.01"}},
    {9, {"vio_undo_bad_landmark_steps=0"}}, // As it was before version 34, for the stuck pictures
};

struct Settings
{
	std::string text, basalt, masks = "recorded", library;
	double time_ms = 0;
	int threads = 0;
	bool simple_lens = false;
	fs::path lenses;
	fs::path calibration;
	std::set<int> cameras{0, 1, 2, 3, 4};
	Vec3 sensor = Vec3::Zero(); //!< Metres
};

double
number(const std::string &text)
{
	size_t used = 0;
	double value = 0;
	try {
		value = std::stod(text, &used);
	} catch (const std::exception &) {
	}
	if (used == 0 || used != text.size())
		throw std::runtime_error("Not a number: " + text);
	return value;
}

Settings
parse(const std::string &text)
{
	Settings s;
	s.text = text;
	// Paths may have spaces in quotes.
	std::istringstream words(text);
	std::string word;
	while (words >> std::ws && !words.eof()) {
		word.clear();
		bool quoted = false;
		for (int c = words.get(); c != EOF && (quoted || !isspace(c)); c = words.get()) {
			if (c == '"')
				quoted = !quoted;
			else
				word += char(c);
		}
		const size_t equals = word.find('=');
		if (equals == word.npos)
			throw std::runtime_error("Not a setting: " + word);
		const std::string name = word.substr(0, equals), value = word.substr(equals + 1);
		if (name == "masks") {
			if (value != "recorded" && value != "none" && value != "controllers" && value != "forearms")
				throw std::runtime_error("Unknown masks: " + value);
			s.masks = value;
		} else if (name == "time") {
			s.time_ms = number(value);
		} else if (name == "threads") {
			s.threads = int(number(value));
			if (s.threads < 1 || s.threads > 4)
				throw std::runtime_error("threads must be 1 to 4");
		} else if (name == "calibration") {
			s.calibration = fs::absolute(value);
		} else if (name == "lens") {
			if (value != "exact" && value != "simple")
				throw std::runtime_error("Unknown lens: " + value);
			s.simple_lens = value == "simple";
		} else if (name == "lenses") {
			s.lenses = fs::absolute(value);
		} else if (name == "library") {
			s.library = fs::absolute(value).string();
		} else if (name == "sensor") {
			std::istringstream list(value);
			std::string one;
			for (int i = 0; i < 3; i++) {
				if (!std::getline(list, one, ','))
					throw std::runtime_error("sensor needs three numbers");
				s.sensor[i] = number(one) / 1000;
			}
		} else if (name == "cameras") {
			s.cameras.clear();
			std::istringstream list(value);
			for (std::string one; std::getline(list, one, ',');)
				s.cameras.insert(int(number(one)));
		} else {
			number(value); // Basalt knows the names.
			s.basalt += (s.basalt.empty() ? "" : ",") + word;
		}
	}
	return s;
}

void
write_cameras(const fs::path &path, const std::vector<Camera> &cameras)
{
	std::ofstream out(path);
	out << "# camera fx fy cx cy, then its place from the motion sensor: x y z w and metres. The lens stays.\n";
	out.precision(10);
	for (size_t i = 0; i < cameras.size(); i++) {
		const Camera &c = cameras[i];
		const Pose &p = c.imu_from_camera;
		out << i << ' ' << c.fx << ' ' << c.fy << ' ' << c.cx << ' ' << c.cy << "  " << p.q.x() << ' ' << p.q.y() << ' '
		    << p.q.z() << ' ' << p.q.w() << "  " << p.p.x() << ' ' << p.p.y() << ' ' << p.p.z() << '\n';
	}
	if (!out)
		throw std::runtime_error("Can't write " + path.string());
}

void
read_cameras(const fs::path &path, const std::set<int> &wanted, std::vector<Camera> &cameras)
{
	std::ifstream in(path);
	if (!in)
		throw std::runtime_error("Can't read " + path.string() + ". Does it need --fit first?");
	size_t found = 0;
	for (std::string line; std::getline(in, line);) {
		std::istringstream words(line);
		int i;
		Camera c;
		double x, y, z, w;
		Vec3 p;
		if (line.empty() || line[0] == '#')
			continue;
		if (!(words >> i >> c.fx >> c.fy >> c.cx >> c.cy >> x >> y >> z >> w >> p[0] >> p[1] >> p[2]) || i < 0 ||
		    size_t(i) >= cameras.size())
			throw std::runtime_error("Can't understand this line in " + path.string() + ": " + line);
		found++;
		if (!wanted.count(i))
			continue;
		Camera &to = cameras[size_t(i)];
		to.fx = c.fx, to.fy = c.fy, to.cx = c.cx, to.cy = c.cy;
		to.imu_from_camera = {Quat(w, x, y, z).normalized(), p};
	}
	if (found == 0)
		throw std::runtime_error("No cameras in " + path.string());
}


//! The cameras that a try uses.
std::vector<Camera>
cameras_of(const Recording &recording, const Settings &s)
{
	std::vector<Camera> cameras = recording.cameras;
	if (!s.lenses.empty())
		read_lenses(s.lenses, cameras);
	if (s.simple_lens)
		for (Camera &c : cameras)
			c.exact.reset();
	if (!s.calibration.empty())
		read_cameras(s.calibration, s.cameras, cameras);
	return cameras;
}


/*
 * One replay
 */

//! Settings of Basalt that the driver would take from the environment too. Those of a try come after them and win.
const std::string &
from_environment()
{
	static const std::string settings = [] {
		auto read = [](const char *name) {
			char value[4096] = "";
			const DWORD length = GetEnvironmentVariableA(name, value, sizeof(value));
			return std::string(length < sizeof(value) ? value : "");
		};
		const std::string ratio = read("BASALT_KEEP_KF"), others = read("BASALT_OPTIONS");
		return (ratio.empty() ? "" : "vio_keep_kf_ratio=" + ratio) + (ratio.empty() || others.empty() ? "" : ",") + others;
	}();
	return settings;
}

class Tracker
{
	t_vit_bundle vit{};
	vit_tracker_t *tracker = nullptr;
	size_t first_stage = 0; //!< Which of its times is the start of the work

	static void
	ok(vit_result_t result, const char *what)
	{
		if (result != VIT_SUCCESS)
			throw std::runtime_error(std::string("Basalt refused: ") + what);
	}

public:
	std::vector<std::string> stages; //!< Their names, as Basalt calls the end of each

	Tracker(const Recording &recording, const std::vector<Camera> &cameras, const Settings &s)
	{
		// Basalt reads these when it is loaded. It has a copy of its own of the runtime library.
		const std::string &before = from_environment();
		const std::string all = before + (before.empty() || s.basalt.empty() ? "" : ",") + s.basalt;
		SetEnvironmentVariableA("BASALT_OPTIONS", all.empty() ? nullptr : all.c_str());
		SetEnvironmentVariableA("BASALT_MAX_THREADS", s.threads ? std::to_string(s.threads).c_str() : nullptr);
		SetEnvironmentVariableA("BASALT_KEEP_KF", nullptr);
		wchar_t self[MAX_PATH] = {};
		GetModuleFileNameW(nullptr, self, MAX_PATH);
		const std::string library = s.library.empty() ? (fs::path(self).parent_path() / "basalt.dll").string() : s.library;
		if (!t_vit_bundle_load(&vit, library.c_str()))
			throw std::runtime_error("Can't load " + library);
		if (!vit.pose_get_openrift_numbers)
			throw std::runtime_error(library + " is too old, it doesn't tell its points");
		vit_config_t config{};
		config.cam_count = uint32_t(cameras.size());
		config.imu_count = 1;
		ok(vit.tracker_create(&config, &tracker), "the settings");
		ok(vit.tracker_enable_extension(tracker, VIT_TRACKER_EXTENSION_POSE_FEATURES, true), "to tell its points");
		ok(vit.tracker_enable_extension(tracker, VIT_TRACKER_EXTENSION_POSE_TIMING, true), "to tell its times");
		vit_tracker_timing_titles titles{};
		ok(vit.tracker_get_timing_titles(tracker, &titles), "to tell its times");
		for (uint32_t i = 0; i < titles.count; i++) {
			if (i > 0 && !stages.empty())
				stages.push_back(titles.titles[i]);
			else if (std::string(titles.titles[i]) == "frames_read_started")
				first_stage = i, stages.push_back("");
		}
		if (!stages.empty())
			stages.erase(stages.begin());
		for (size_t i = 0; i < cameras.size(); i++) {
			const Camera &c = cameras[i];
			vit_camera_calibration_t p{};
			p.camera_index = uint32_t(i);
			p.width = c.width, p.height = c.height, p.frequency = c.hz;
			p.fx = c.fx, p.fy = c.fy, p.cx = c.cx, p.cy = c.cy;
			if (c.exact) {
				p.model = VIT_CAMERA_DISTORTION_FISHEYE62;
				p.distortion_count = 8;
				std::copy(c.exact->begin(), c.exact->end(), p.distortion);
			} else {
				p.model = VIT_CAMERA_DISTORTION_KB4;
				p.distortion_count = 4;
				std::copy(c.k.begin(), c.k.end(), p.distortion);
			}
			const Eigen::Matrix3d r = c.imu_from_camera.q.toRotationMatrix();
			for (int y = 0; y < 3; y++) {
				for (int x = 0; x < 3; x++)
					p.transform[y * 4 + x] = r(y, x);
				p.transform[y * 4 + 3] = c.imu_from_camera.p[y];
			}
			p.transform[15] = 1;
			ok(vit.tracker_add_camera_calibration(tracker, &p), "a camera");
		}
		vit_imu_calibration_t imu{};
		size_t at = 0;
		for (vit_inertial_calibration_t *one : {&imu.accel, &imu.gyro}) {
			auto take = [&](double *to, size_t count) {
				for (size_t i = 0; i < count; i++, at += 8)
					to[i] = recording.sensor.at<double>(at);
			};
			take(one->transform, 9), take(one->offset, 3), take(one->bias_std, 3), take(one->noise_std, 3);
		}
		imu.frequency = recording.sensor.at<double>(at);
		ok(vit.tracker_add_imu_calibration(tracker, &imu), "the motion sensor");
		ok(vit.tracker_start(tracker), "to start");
	}

	void
	sample(const Imu &s)
	{
		vit_imu_sample_t v{};
		v.timestamp = s.t;
		v.ax = float(s.accel.x()), v.ay = float(s.accel.y()), v.az = float(s.accel.z());
		v.wx = float(s.gyro.x()), v.wy = float(s.gyro.y()), v.wz = float(s.gyro.z());
		ok(vit.tracker_push_imu_sample(tracker, &v), "a motion sample");
	}

	//! Gives it the pictures of one exposure and waits for the pose.
	Tracked
	pictures(int64_t t, std::vector<vit_img_sample_t> &images, std::vector<openrift_slam_point> &points)
	{
		const int64_t start = os_monotonic_get_ns();
		for (vit_img_sample_t &image : images) {
			image.timestamp = t;
			ok(vit.tracker_push_img_sample(tracker, &image), "a picture");
		}
		vit_pose_t *pose = nullptr;
		while (true) {
			ok(vit.tracker_pop_pose(tracker, &pose), "to give a pose");
			if (pose)
				break;
			const double waited = double(os_monotonic_get_ns() - start) / 1e9;
			if (waited > 20)
				throw std::runtime_error("No pose for 20 s");
			if (waited > 0.002)
				os_nanosleep(100'000);
			else
				SwitchToThread();
		}
		Tracked out;
		out.ms = double(os_monotonic_get_ns() - start) / 1e6;
		vit_pose_data_t d{};
		ok(vit.pose_get_data(pose, &d), "to give a pose");
		out.t = d.timestamp;
		out.world_from_imu = {Quat(d.ow, d.ox, d.oy, d.oz).normalized(), {d.px, d.py, d.pz}};
		out.velocity = {d.vx, d.vy, d.vz};
		openrift_slam_numbers n{};
		points.clear();
		if (vit.pose_get_openrift_numbers(pose, &n)) {
			out.accel_bias = Vec3(n.accel_bias), out.gyro_bias = Vec3(n.gyro_bias);
			out.keyframe = n.keyframe != 0;
			points.assign(n.points, n.points + n.point_count);
			for (const openrift_slam_point &p : points) {
				out.points[std::min<size_t>(p.camera, kCameras - 1)]++;
				out.placed += std::isfinite(p.error_x) && std::isfinite(p.error_y);
			}
		}
		vit_pose_timing_t times{};
		if (vit.pose_get_timing(pose, &times) == VIT_SUCCESS)
			for (size_t i = first_stage + 1; i < times.count; i++)
				out.stages.push_back(double(times.timestamps[i] - times.timestamps[i - 1]) / 1e6);
		vit.pose_destroy(pose);
		return out;
	}
};

const wchar_t *const kPointsName = L"RIFTS_REPLAY_POINTS"; //!< Tells the processes for the tries about --points

//! A recording without pictures, as t_slam_recorder.hpp describes it.
class PointsFile
{
	std::ofstream file;
	std::vector<char> bytes;

	template <typename T>
	void
	put(T value)
	{
		const char *from = reinterpret_cast<const char *>(&value);
		bytes.insert(bytes.end(), from, from + sizeof(value));
	}
	static int16_t
	off(float pixels)
	{
		return std::isfinite(pixels) ? int16_t(std::clamp(std::lround(pixels * 256), -32767L, 32767L)) : INT16_MIN;
	}

public:
	explicit PointsFile(const fs::path &path) : file(path, std::ios::binary)
	{
		file.write("RSHT\1\0\0\0", 8);
	}
	void
	record(char type, const void *contents, size_t size)
	{
		const uint32_t length = uint32_t(size);
		file.put(type);
		file.write(reinterpret_cast<const char *>(&length), sizeof(length));
		file.write(static_cast<const char *>(contents), std::streamsize(size));
	}
	void
	pose(const Tracked &p, const std::vector<openrift_slam_point> &points)
	{
		bytes.clear();
		put(p.t);
		const auto &q = p.world_from_imu.q;
		for (double v : {q.x(), q.y(), q.z(), q.w()})
			put(float(v));
		for (const Vec3 &v : {Vec3(p.world_from_imu.p), Vec3(p.velocity), Vec3(p.accel_bias), Vec3(p.gyro_bias)})
			for (int i = 0; i < 3; i++)
				put(float(v[i]));
		put(uint8_t((p.keyframe ? 1 : 0) | 2));
		put(uint16_t(points.size()));
		for (const openrift_slam_point &o : points) {
			const bool known = std::isfinite(o.error_x) && std::isfinite(o.error_y);
			put(uint32_t(o.id));
			put(uint8_t(o.camera));
			put(uint16_t(std::clamp(std::lround(o.x * 64), 0L, 65535L)));
			put(uint16_t(std::clamp(std::lround(o.y * 64), 0L, 65535L)));
			put(known ? off(o.error_x) : int16_t(INT16_MIN));
			put(known ? off(o.error_y) : int16_t(INT16_MIN));
			put(o.inverse_distance);
		}
		record('P', bytes.data(), bytes.size());
	}
};

std::vector<Tracked>
replay(const fs::path &folder,
       const Recording &recording,
       const std::vector<Camera> &cameras,
       const Settings &s,
       double fps,
       const std::function<void(const std::vector<openrift_slam_point> &)> &look = {},
       std::vector<std::string> *stages = nullptr,
       PointsFile *numbers = nullptr)
{
	Tracker tracker(recording, cameras, s);
	if (stages)
		*stages = tracker.stages;
	Reader reader(file_of(folder), true);
	const int64_t later = int64_t(s.time_ms * 1e6);
	std::vector<Tracked> out;
	std::vector<Record> exposure;
	std::vector<openrift_slam_point> points;
	int64_t next_ns = os_monotonic_get_ns();

	auto track = [&] {
		std::vector<vit_img_sample_t> images(exposure.size());
		std::vector<std::vector<vit_mask_t>> masks(exposure.size());
		const int64_t t = exposure[0].at<int64_t>(0);
		for (size_t i = 0; i < exposure.size(); i++) {
			Record &f = exposure[i];
			const unsigned count = f.at<uint8_t>(13);
			for (unsigned m = 0; m < count; m++) {
				const size_t at = 14 + m * 17;
				const uint8_t flags = f.at<uint8_t>(at + 16);
				const bool use = s.masks == "recorded"      ? (flags & 1) != 0
				                 : s.masks == "controllers" ? (flags & 2) == 0
				                                            : s.masks == "forearms";
				if (use)
					masks[i].push_back({f.at<float>(at), f.at<float>(at + 4), f.at<float>(at + 8), f.at<float>(at + 12)});
			}
			vit_img_sample_t &image = images[i];
			image.cam_index = uint32_t(i);
			image.width = f.at<uint16_t>(9), image.height = f.at<uint16_t>(11);
			image.stride = image.width, image.size = image.width * image.height;
			image.data = f.bytes.data() + 14 + count * 17;
			image.format = VIT_IMAGE_FORMAT_L8;
			image.mask_count = uint32_t(masks[i].size());
			image.masks = masks[i].data();
			if (f.bytes.size() != 14 + count * 17 + size_t(image.size) || image.width != uint32_t(cameras[i].width) ||
			    image.height != uint32_t(cameras[i].height))
				throw std::runtime_error("A picture has the wrong size");
		}
		if (fps > 0) {
			next_ns += int64_t(1e9 / fps);
			const int64_t wait = next_ns - os_monotonic_get_ns();
			if (wait > 0)
				os_nanosleep(wait);
			else
				next_ns -= wait;
		}
		Tracked p = tracker.pictures(t + later, images, points);
		p.step = recording.step_at(t);
		out.push_back(p);
		if (look)
			look(points);
		if (numbers)
			numbers->pose(p, points);
		exposure.clear();
	};

	Record r;
	int64_t last_imu = INT64_MIN;
	while (reader.next(r)) {
		if (numbers && strchr("CLJI", r.type))
			numbers->record(r.type, r.bytes.data(), r.bytes.size());
		if (r.type == 'I') {
			const Imu sample{r.at<int64_t>(0), r.vec(8), r.vec(20)};
			if (sample.t <= last_imu)
				continue;
			// Basalt needs the motion up to the picture and one sample after it.
			tracker.sample(sample);
			last_imu = sample.t;
		} else if (r.type == 'F') {
			const uint8_t camera = r.at<uint8_t>(8);
			if (camera == 0)
				exposure.clear(); // One that was cut off, or that waits for motion which never came.
			if (camera != exposure.size() || camera >= cameras.size() ||
			    (camera > 0 && r.at<int64_t>(0) != exposure[0].at<int64_t>(0)))
				continue;
			exposure.push_back(std::move(r));
			r = {};
		} else {
			continue;
		}
		if (exposure.size() == cameras.size() && last_imu > exposure[0].at<int64_t>(0) + later)
			track();
	}
	if (out.size() < 100)
		throw std::runtime_error("There are only " + std::to_string(out.size()) + " pictures in it");
	return out;
}


/*
 * Many replays
 */

fs::path
data_folder()
{
	wchar_t path[1024] = {};
	if (GetEnvironmentVariableW(L"LOCALAPPDATA", path, 1024) == 0)
		throw std::runtime_error("LOCALAPPDATA is not set");
	return fs::path(path) / "monado";
}

fs::path
newest_recording()
{
	fs::path best;
	std::error_code error;
	for (const auto &f : fs::directory_iterator(data_folder() / "recordings", error))
		if (fs::exists(f.path() / "head-tracking.bin") && f.path() > best)
			best = f.path();
	if (best.empty())
		throw std::runtime_error("There is no recording in " + (data_folder() / "recordings").string());
	return best;
}

void
write_poses(const fs::path &path, const std::vector<Tracked> &poses)
{
	std::ofstream out(path);
	out << "time_ns,step,qx,qy,qz,qw,x,y,z,vx,vy,vz,bax,bay,baz,bgx,bgy,bgz,keyframe,cam0,cam1,cam2,cam3,cam4,placed,ms\n";
	for (const Tracked &p : poses) {
		out << p.t << ',' << p.step;
		out.precision(9);
		for (double v : {p.world_from_imu.q.x(), p.world_from_imu.q.y(), p.world_from_imu.q.z(), p.world_from_imu.q.w()})
			out << ',' << v;
		for (const Vec3 *v : {&p.world_from_imu.p, &p.velocity, &p.accel_bias, &p.gyro_bias})
			out << ',' << v->x() << ',' << v->y() << ',' << v->z();
		out << ',' << p.keyframe;
		for (int n : p.points)
			out << ',' << n;
		out << ',' << p.placed << ',' << p.ms << '\n';
	}
}

const std::pair<const char *, const char *> kColumns[] = {
    {"over2mm_per_min", ">2mm/min"},
    {"over4mm_per_min", ">4mm/min"},
    {"jump_max_mm", "max mm"},
    {"stuck_longest_pictures", "stuck"},
    {"step8_table_largest_mm", "table"},
    {"step9_table_largest_mm", "+hands"},
    {"slide_p95_mm", "slide"},
    {"step2_controller_p95_mm", "ctrl"},
    {"turn_error_5s_p95_deg", "turn deg"},
    {"points_cam0", "cam0"},
    {"points_cam1", "cam1"},
    {"points_cam2", "cam2"},
    {"points_cam3", "cam3"},
    {"points_cam4", "cam4"},
    {"ms_p95", "ms p95"},
};

void
print_header()
{
	for (const auto &[name, title] : kColumns)
		printf("%9s", title);
	printf("  settings\n");
}

void
print_row(const Results &r, const std::string &settings)
{
	for (const auto &[name, title] : kColumns) {
		const double v = find(r, name);
		if (std::isnan(v))
			printf("%9s", "-");
		else
			printf(v >= 100 ? "%9.0f" : "%9.2f", v);
	}
	printf("  %s\n", settings.empty() ? "(today's)" : settings.c_str());
	fflush(stdout);
}

struct Try
{
	std::string settings;
	int repeat;
	fs::path base; //!< Of its files, without an extension
	HANDLE process = nullptr;
	bool ok = false;
	Results results;
};

std::wstring
quoted(const std::wstring &text)
{
	std::wstring out = L"\"";
	size_t slashes = 0;
	for (wchar_t c : text) {
		if (c == L'\\') {
			slashes++;
			continue;
		}
		out.append(c == L'"' ? slashes * 2 + 1 : slashes, L'\\');
		slashes = 0;
		out += c;
	}
	out.append(slashes * 2, L'\\');
	return out + L"\"";
}

//! A process of its own for each, since Basalt's threads and settings belong to the whole process.
HANDLE
begin(const Try &one, const fs::path &recording, double fps, HANDLE job)
{
	wchar_t self[MAX_PATH] = {};
	GetModuleFileNameW(nullptr, self, MAX_PATH);
	std::wstring command = quoted(self) + L" " + quoted(recording.wstring()) + L" --one " +
	                       quoted(fs::path(one.settings).wstring()) + L" " + quoted(one.base.wstring()) + L" --fps " +
	                       std::to_wstring(fps);
	SECURITY_ATTRIBUTES inherit{sizeof(inherit), nullptr, TRUE};
	const HANDLE log = CreateFileW((one.base.wstring() + L".log").c_str(), GENERIC_WRITE, FILE_SHARE_READ, &inherit,
	                               CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
	STARTUPINFOW info{};
	info.cb = sizeof(info);
	info.dwFlags = STARTF_USESTDHANDLES;
	info.hStdOutput = info.hStdError = log;
	PROCESS_INFORMATION process{};
	const BOOL started = CreateProcessW(self, command.data(), nullptr, nullptr, TRUE,
	                                    CREATE_SUSPENDED | BELOW_NORMAL_PRIORITY_CLASS, nullptr, nullptr, &info, &process);
	if (log != INVALID_HANDLE_VALUE)
		CloseHandle(log);
	if (!started)
		throw std::runtime_error("Can't start another process");
	AssignProcessToJobObject(job, process.hProcess); // They end with this one.
	ResumeThread(process.hThread);
	CloseHandle(process.hThread);
	return process.hProcess;
}

int
run_all(const fs::path &recording, const fs::path &out, const std::vector<std::pair<std::string, int>> &wanted, int jobs,
        double fps, bool profile)
{
	std::vector<Try> tries;
	int most = 0;
	for (const auto &[settings, repeats] : wanted)
		most = std::max(most, repeats);
	// All settings once before any of them again, so that stopping early leaves something to compare.
	for (int k = 0; k < most; k++)
		for (size_t i = 0; i < wanted.size(); i++)
			if (k < wanted[i].second) {
				char name[32];
				snprintf(name, sizeof(name), "%02zu-%d", i, k + 1);
				tries.push_back({wanted[i].first, k + 1, out / name, nullptr, false, {}});
			}
	const HANDLE job = CreateJobObjectW(nullptr, nullptr);
	JOBOBJECT_EXTENDED_LIMIT_INFORMATION limits{};
	limits.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
	SetInformationJobObject(job, JobObjectExtendedLimitInformation, &limits, sizeof(limits));

	printf("%zu replays, results in %s\n\n", tries.size(), out.string().c_str());
	print_header();
	size_t next = 0, failed = 0;
	std::vector<Try *> running;
	while (next < tries.size() || !running.empty()) {
		while (next < tries.size() && int(running.size()) < jobs) {
			Try &one = tries[next++];
			one.process = begin(one, recording, fps, job);
			running.push_back(&one);
		}
		std::vector<HANDLE> handles;
		for (Try *one : running)
			handles.push_back(one->process);
		const DWORD which = WaitForMultipleObjects(DWORD(handles.size()), handles.data(), FALSE, INFINITE);
		if (which >= handles.size())
			throw std::runtime_error("Can't wait for the replays");
		Try &one = *running[which];
		running.erase(running.begin() + which);
		DWORD code = 1;
		GetExitCodeProcess(one.process, &code);
		CloseHandle(one.process);
		std::ifstream in(one.base.string() + ".txt");
		std::string name;
		double value;
		std::string text;
		while (in >> name >> text)
			value = text == "nan" ? kNone : atof(text.c_str()), one.results.emplace_back(name, value);
		one.ok = code == 0 && !one.results.empty();
		if (one.ok) {
			print_row(one.results, one.settings);
		} else {
			failed++;
			printf("  failed: %s, see %s.log\n", one.settings.c_str(), one.base.string().c_str());
		}
	}
	CloseHandle(job);

	std::vector<std::string> names;
	for (const Try &one : tries)
		for (const auto &[name, value] : one.results)
			if (std::find(names.begin(), names.end(), name) == names.end())
				names.push_back(name);
	std::ofstream table(out / "results.csv");
	table << "settings,repeat";
	for (const std::string &name : names)
		table << ',' << name;
	table << '\n';
	for (const Try &one : tries) {
		if (!one.ok)
			continue;
		std::string text = one.settings.empty() ? "(today's)" : one.settings;
		for (size_t i = 0; (i = text.find('"', i)) != text.npos; i += 2)
			text.insert(i, 1, '"');
		table << '"' << text << "\"," << one.repeat;
		for (const std::string &name : names) {
			const double v = find(one.results, name);
			table << ',';
			if (!std::isnan(v))
				table << v;
		}
		table << '\n';
	}
	if (most > 1) {
		printf("\nMean of the repeats\n");
		print_header();
		for (const auto &[settings, repeats] : wanted) {
			Results mean;
			for (const std::string &name : names) {
				double sum = 0;
				int count = 0;
				for (const Try &one : tries)
					if (one.ok && one.settings == settings && !std::isnan(find(one.results, name)))
						sum += find(one.results, name), count++;
				mean.emplace_back(name, count ? sum / count : kNone);
			}
			print_row(mean, settings);
		}
	}
	if (profile) {
		printf("\nWhere the time goes, in ms for a picture: mean, and 95 %% of them stay under\n");
		for (const auto &[settings, repeats] : wanted) {
			printf("\n%s\n", settings.empty() ? "(today's)" : settings.c_str());
			auto mean = [&, &settings = settings](const std::string &name) {
				double sum = 0;
				int count = 0;
				for (const Try &one : tries)
					if (one.ok && one.settings == settings && !std::isnan(find(one.results, name)))
						sum += find(one.results, name), count++;
				return count ? sum / count : kNone;
			};
			for (const std::string &name : names)
				if (name.rfind("stage_", 0) == 0)
					printf("  %-45s%8.2f%8.2f\n", name.c_str() + 6, mean(name), mean("stage95_" + name.substr(6)));
			printf("  %-45s%8.2f%8.2f\n", "all of it (median)", mean("ms_median"), mean("ms_p95"));
		}
	}
	printf("\nmax: largest jump. stuck: most pictures in a row that corrected nothing. table, +hands: largest movement in mm with the headset on the table, in steps 8 and 9.\n"
	       "slide: movement in 0.7 s while the head doesn't turn. ctrl: how far a controller on the table seems to move.\n"
	       "All numbers are in results.csv.\n");
	return failed ? 1 : 0;
}

int
run_one(const fs::path &recording, const std::string &text, const fs::path &base, double fps)
{
	Recording r = read_recording(recording, T_DISTORTION_FISHEYE_KB4);
	const Settings s = parse(text);
	move_sensor(r, s.sensor);
	const std::vector<Camera> cameras = cameras_of(r, s);
	printf("Lenses: %s\n", cameras[0].exact ? "exact" : "simplified");
	std::vector<std::string> stages;
	std::unique_ptr<PointsFile> numbers;
	if (GetEnvironmentVariableW(kPointsName, nullptr, 0) > 0)
		numbers = std::make_unique<PointsFile>(base.string() + ".bin");
	const std::vector<Tracked> poses = replay(recording, r, cameras, s, fps, {}, &stages, numbers.get());
	write_poses(base.string() + ".csv", poses);
	std::ofstream out(base.string() + ".txt");
	out.precision(8);
	for (const auto &[name, value] : judge(r, poses))
		if (std::isnan(value))
			out << name << " nan\n";
		else
			out << name << ' ' << value << '\n';
	for (size_t i = 0; i < stages.size(); i++) {
		std::vector<double> ms;
		for (size_t k = 90; k < poses.size(); k++)
			if (i < poses[k].stages.size())
				ms.push_back(poses[k].stages[i]);
		if (ms.empty())
			continue;
		double sum = 0;
		for (double v : ms)
			sum += v;
		out << "stage_" << stages[i] << ' ' << sum / double(ms.size()) << '\n';
		out << "stage95_" << stages[i] << ' ' << percentile(ms, 0.95) << '\n';
	}
	out.close();
	return out ? 0 : 1;
}

int
info(const fs::path &recording)
{
	const Recording r = read_recording(recording, T_DISTORTION_FISHEYE_KB4);
	Reader reader(file_of(recording), true);
	Record f;
	std::map<char, size_t> records;
	uint64_t masked = 0, forearms = 0, pictures = 0;
	std::vector<double> exposures, gains, waits;
	int64_t first = 0, last = 0;
	while (reader.next(f)) {
		records[f.type]++;
		if (f.type == 'X')
			exposures.push_back(f.at<uint16_t>(8)), gains.push_back(f.at<uint8_t>(10) / 16.0);
		if (f.type != 'F' || f.at<uint8_t>(8) != 0)
			continue;
		const int64_t t = f.at<int64_t>(0);
		if (pictures++ == 0)
			first = t;
		else
			waits.push_back(double(t - last) / 1e6);
		last = t;
		bool any = false, arm = false;
		for (unsigned m = 0; m < f.at<uint8_t>(13); m++) {
			const uint8_t flags = f.at<uint8_t>(14 + m * 17 + 16);
			any |= (flags & 1) != 0, arm |= flags == 3;
		}
		masked += any, forearms += arm;
	}
	const double seconds = double(last - first) / 1e9;
	printf("%s\n%.1f s, %llu pictures of all cameras, longest gap %.0f ms, %.0f motion samples a second\n",
	       recording.string().c_str(), seconds, (unsigned long long)pictures, percentile(waits, 1),
	       double(r.imu.size()) / (double(r.imu.back().t - r.imu.front().t) / 1e9));
	printf("Exposure %.0f to %.0f, gain %.1f to %.1f. Front left picture with controllers masked %.0f %%, with forearms "
	       "%.0f %%\n",
	       percentile(exposures, 0), percentile(exposures, 1), percentile(gains, 0), percentile(gains, 1),
	       100.0 * double(masked) / double(std::max<uint64_t>(1, pictures)),
	       100.0 * double(forearms) / double(std::max<uint64_t>(1, pictures)));
	printf("Head poses given to SteamVR %zu, controllers placed %zu times, tracking started over %d times\n", records['H'],
	       r.seen.size(), r.restarts);
	for (size_t i = 0; i < r.steps.size(); i++)
		if (r.steps[i].second != 0) // Getting ready
			printf("Step %d from %.1f s\n", r.steps[i].second, double(r.steps[i].first - first) / 1e9);
	for (size_t i = 0; i < r.tuning.size(); i++)
		printf("%s from %.1f s: %s\n", i ? "Changed" : "Tuning page", double(r.tuning[i].first - first) / 1e9,
		       r.tuning[i].second.c_str());
	if (r.live.size() > 100) {
		printf("\nWhen it was recorded:\n");
		for (const auto &[name, value] : judge(r, r.live))
			if (!std::isnan(value) && name.rfind("ms_", 0) != 0)
				printf("  %-40s %.3f\n", name.c_str(), value);
	}
	return 0;
}

int
fit(const fs::path &recording, const fs::path &out, const std::string &text, const fs::path &save_as)
{
	const Recording r = read_recording(recording, T_DISTORTION_FISHEYE_KB4);
	Settings s = parse(text);
	const std::vector<Camera> cameras = cameras_of(r, s);
	printf("Lenses: %s\n", cameras[0].exact ? "exact" : "simplified");
	constexpr double kLimit = 0.005; // Basalt's own
	// With a wide limit, Basalt keeps the matches that it would drop, and some wrong ones.
	if (s.basalt.find("optical_flow_epipolar_error") == s.basalt.npos)
		s.basalt += (s.basalt.empty() ? "" : ",") + std::string("optical_flow_epipolar_error=0.05");
	printf("Tracking once with a wide limit for the matches ...\n");
	fflush(stdout);
	std::vector<std::vector<Match>> matches(cameras.size());
	std::map<std::pair<uint32_t, int>, int> age;
	int picture = 0;
	replay(recording, r, cameras, s, 0, [&](const std::vector<openrift_slam_point> &points) {
		picture++;
		std::map<uint32_t, Eigen::Vector2d> first;
		for (const auto &p : points)
			if (p.camera == 0)
				first[p.id] = {p.x, p.y};
		for (const auto &p : points) {
			const auto a = first.find(p.id);
			if (p.camera == 0 || a == first.end())
				continue;
			// A point that stays gives the same again and again.
			int &last = age[{p.id, int(p.camera)}];
			if (last != 0 && picture - last < 10)
				continue;
			last = picture;
			matches[p.camera].push_back({p.id, int(p.camera), a->second, {p.x, p.y}});
		}
	});

	printf("\nPart of the matches with the first camera that a limit of %.3f drops, by where the first camera saw them:\n",
	       kLimit);
	for (size_t k = 1; k < cameras.size(); k++) {
		int all[3][3] = {}, dropped[3][3] = {}, total = 0;
		for (const Match &m : matches[k]) {
			const int x = std::clamp(int(m.first.x() * 3 / cameras[0].width), 0, 2),
			          y = std::clamp(int(m.first.y() * 3 / cameras[0].height), 0, 2);
			const bool drop = epipolar_error(cameras[0], cameras[k], m) > kLimit;
			all[y][x]++, dropped[y][x] += drop, total += drop;
		}
		printf("Camera %zu: %d of %zu\n", k, total, matches[k].size());
		for (int y = 0; y < 3; y++) {
			printf("  %s", y == 0 ? "top   " : y == 1 ? "middle" : "bottom");
			for (int x = 0; x < 3; x++)
				if (all[y][x] < 10)
					printf("              -");
				else
					printf("  %3.0f %% of %5d", 100.0 * dropped[y][x] / all[y][x], all[y][x]);
			printf("\n");
		}
	}

	printf("\nCameras, compared with those it started from. Half of the matches were not used, only checked:\n");
	std::vector<Camera> better = cameras;
	for (size_t k = 1; k < cameras.size(); k++) {
		const Fit f = fit_camera(cameras[0], cameras[k], matches[k], kLimit);
		if (std::isnan(f.kept_after)) {
			printf("Camera %zu: only %zu matches, left as it is\n", k, f.matches);
			continue;
		}
		better[k] = f.camera;
		const auto &x = f.change;
		printf("Camera %zu: turned %.3f %.3f %.3f deg, moved %.2f %.2f %.2f mm, zoom %+.2f %%, centre %+.2f %+.2f px\n"
		       "          within the limit %.1f %% -> %.1f %%, typical error %.5f -> %.5f\n",
		       k, x[0] * 180 / M_PI, x[1] * 180 / M_PI, x[2] * 180 / M_PI, x[3] * 1e3, x[4] * 1e3, x[5] * 1e3,
		       (std::exp(x[6]) - 1) * 100, x[7], x[8], 100 * f.kept_before, 100 * f.kept_after, f.median_before,
		       f.median_after);
	}
	write_cameras(out / "cameras.txt", better);
	if (!save_as.empty())
		write_cameras(save_as, better);
	printf("\nSaved in %s\nTurns, zoom and centre can stand in for each other, so look at the whole and not at one number.\n",
	       (out / "cameras.txt").string().c_str());
	return 0;
}

int
run(const std::vector<std::string> &args)
{
	fs::path recording, out;
	std::vector<std::pair<std::string, int>> tries;
	std::vector<int> groups;
	bool want_info = false, want_fit = false, profile = false;
	int repeat = 3, jobs = 1;
	double fps = 0;
	std::string one_settings, one_base;
	fs::path lenses;
	for (size_t i = 0; i < args.size(); i++) {
		const std::string &a = args[i];
		auto value = [&]() -> const std::string & {
			if (i + 1 >= args.size())
				throw std::runtime_error("Something is missing after " + a);
			return args[++i];
		};
		if (a == "--help" || a == "-h") {
			fputs(kHelp, stdout);
			return 0;
		} else if (a == "--info") {
			want_info = true;
		} else if (a == "--profile") {
			profile = true;
		} else if (a == "--points") {
			SetEnvironmentVariableW(kPointsName, L"1");
		} else if (a == "--fit") {
			want_fit = true;
		} else if (a == "--group") {
			do
				groups.push_back(int(number(value())));
			while (i + 1 < args.size() && args[i + 1].find_first_not_of("0123456789") == std::string::npos);
		} else if (a == "--set") {
			tries.emplace_back(value(), 0);
		} else if (a == "--file") {
			std::ifstream in(value());
			if (!in)
				throw std::runtime_error("Can't read " + args[i]);
			for (std::string line; std::getline(in, line);)
				if (!line.empty() && line[0] != '#')
					tries.emplace_back(line, 0);
		} else if (a == "--repeat") {
			repeat = std::clamp(int(number(value())), 1, 100);
		} else if (a == "--jobs") {
			jobs = std::clamp(int(number(value())), 1, 32);
		} else if (a == "--out") {
			out = value();
		} else if (a == "--lenses") {
			lenses = fs::absolute(value());
		} else if (a == "--fps") {
			fps = number(value());
		} else if (a == "--one") {
			one_settings = value();
			one_base = value();
		} else if (a.rfind("--", 0) == 0) {
			throw std::runtime_error("Unknown: " + a);
		} else {
			recording = a;
		}
	}
	if (!want_info && !want_fit && groups.empty() && tries.empty() && one_base.empty()) {
		fputs(kHelp, stdout);
		return 2;
	}
	if (recording.empty())
		recording = newest_recording();
	else if (!fs::exists(recording) && fs::exists(data_folder() / "recordings" / recording))
		recording = data_folder() / "recordings" / recording;
	recording = fs::absolute(recording);
	if (!one_base.empty())
		return run_one(recording, one_settings, one_base, fps);
	if (want_info)
		return info(recording);
	// They belong to the headset, so they go into every try that doesn't name its own.
	auto with_lenses = [&](const std::string &text) {
		if (lenses.empty() || !parse(text).lenses.empty())
			return text;
		return text + (text.empty() ? "" : " ") + "lenses=\"" + lenses.string() + "\"";
	};
	if (!lenses.empty()) {
		std::vector<Camera> check(kCameras);
		read_lenses(lenses, check); // Better to complain now than in every try.
	}
	if (!from_environment().empty())
		printf("In every try, from the environment: %s\n", from_environment().c_str());
	const fs::path home = out.empty() ? data_folder() / "replays" / recording.filename() : fs::absolute(out);
	if (want_fit) {
		fs::create_directories(home);
		return fit(recording, home, with_lenses(tries.empty() ? "" : tries[0].first), {});
	}

	std::vector<std::pair<std::string, int>> all;
	auto add = [&](const std::string &text, int times) {
		const std::string settings = with_lenses(text);
		for (const auto &[have, n] : all)
			if (have == settings)
				return;
		parse(settings); // Better to complain now than after an hour.
		all.emplace_back(settings, times);
	};
	const bool alone = groups.size() == 1 && groups[0] == 1 && tries.empty();
	if (!groups.empty())
		add("", alone || std::count(groups.begin(), groups.end(), 1) ? std::max(5, repeat) : repeat);
	for (int g : groups) {
		const auto found = kGroups.find(g);
		if (found == kGroups.end())
			throw std::runtime_error("There is no group " + std::to_string(g));
		for (std::string text : found->second) {
			const size_t at = text.find("FIT");
			if (at != text.npos)
				text.replace(at, 3, "\"" + (home / "cameras.txt").string() + "\"");
			add(text, repeat);
		}
	}
	for (const auto &[text, n] : tries)
		add(text, repeat);
	SYSTEMTIME now;
	GetLocalTime(&now);
	char name[32];
	snprintf(name, sizeof(name), "%02d%02d-%02d%02d%02d", now.wMonth, now.wDay, now.wHour, now.wMinute, now.wSecond);
	const fs::path results = home / name;
	fs::create_directories(results);
	return run_all(recording, results, all, jobs, fps, profile);
}

} // namespace

int
main(int argc, char **argv)
{
	int code = 1;
	try {
		code = run({argv + 1, argv + argc});
	} catch (const std::exception &e) {
		fflush(stdout);
		fprintf(stderr, "%s\n", e.what());
	}
	fflush(nullptr);
	std::cout.flush();
	// Basalt's threads still wait for pictures, and there is nothing to save any more.
	TerminateProcess(GetCurrentProcess(), UINT(code));
	return code;
}
