// Copyright 2021-2024, Collabora, Ltd.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief SLAM tracking code.
 * @author Mateo de Mayo <mateo.demayo@collabora.com>
 * @ingroup aux_tracking
 */

#include "xrt/xrt_config_have.h"
#include "xrt/xrt_defines.h"
#include "xrt/xrt_tracking.h"
#include "xrt/xrt_frameserver.h"

#include "util/u_debug.h"
#include "util/u_tune.h"
#include "util/u_logging.h"
#include "util/u_misc.h"
#include "util/u_sink.h"
#include "util/u_var.h"
#include "util/u_trace_marker.h"

#include "os/os_file.h"
#include "os/os_threading.h"

#include "math/m_api.h"
#include "math/m_filter_fifo.h"
#include "math/m_filter_one_euro.h"
#include "math/m_predict.h"
#include "math/m_relation_history.h"
#include "math/m_space.h"
#include "math/m_vec3.h"

#include "tracking/t_euroc_recorder.h"
#include "tracking/t_openvr_tracker.h"
#include "tracking/t_tracking.h"
#include "tracking/t_vit_loader.h"
#include "tracking/t_dead_reckoning.h"
#include "tracking/t_pose_blend.h"
#include "tracking/t_head_filter.hpp"
#include "tracking/t_slam_moving_pictures.hpp"
#include "tracking/t_slam_recorder.hpp"

#include "vit/vit_interface.h"

#include <opencv2/core/mat.hpp>
#include <opencv2/core/version.hpp>

#include <algorithm>
#include <atomic>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <mutex>
#include <shared_mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>


//! @todo Get preferred system from systems found at build time
#define PREFERRED_VIT_SYSTEM_LIBRARY "libbasalt.so"

#define SLAM_TRACE(...) U_LOG_IFL_T(t.log_level, __VA_ARGS__)
#define SLAM_DEBUG(...) U_LOG_IFL_D(t.log_level, __VA_ARGS__)
#define SLAM_INFO(...) U_LOG_IFL_I(t.log_level, __VA_ARGS__)
#define SLAM_WARN(...) U_LOG_IFL_W(t.log_level, __VA_ARGS__)
#define SLAM_ERROR(...) U_LOG_IFL_E(t.log_level, __VA_ARGS__)
#define SLAM_ASSERT(predicate, ...)                                                                                    \
	do {                                                                                                           \
		bool p = predicate;                                                                                    \
		if (!p) {                                                                                              \
			U_LOG(U_LOGGING_ERROR, __VA_ARGS__);                                                           \
			assert(false && "SLAM_ASSERT failed: " #predicate);                                            \
			exit(EXIT_FAILURE);                                                                            \
		}                                                                                                      \
	} while (false);
#define SLAM_ASSERT_(predicate) SLAM_ASSERT(predicate, "Assertion failed " #predicate)

// Debug assertions, not vital but useful for finding errors
#ifdef NDEBUG
#define SLAM_DASSERT(predicate, ...) (void)(predicate)
#define SLAM_DASSERT_(predicate) (void)(predicate)
#else
#define SLAM_DASSERT(predicate, ...) SLAM_ASSERT(predicate, __VA_ARGS__)
#define SLAM_DASSERT_(predicate) SLAM_ASSERT_(predicate)
#endif

//! @see t_slam_tracker_config
DEBUG_GET_ONCE_LOG_OPTION(slam_log, "SLAM_LOG", U_LOGGING_INFO)
DEBUG_GET_ONCE_OPTION(vit_system_library_path, "VIT_SYSTEM_LIBRARY_PATH", nullptr)
DEBUG_GET_ONCE_OPTION(slam_config, "SLAM_CONFIG", nullptr)
DEBUG_GET_ONCE_BOOL_OPTION(slam_ui, "SLAM_UI", false)
// Unknown backends remain opt-in; safety-patched backends advertise recreation support.
DEBUG_GET_ONCE_OPTION(slam_backend_recreate_override, "SLAM_BACKEND_RECREATE", nullptr)
DEBUG_GET_ONCE_BOOL_OPTION(slam_backend_recreate, "SLAM_BACKEND_RECREATE", false)
DEBUG_GET_ONCE_BOOL_OPTION(slam_submit_from_start, "SLAM_SUBMIT_FROM_START", false)
DEBUG_GET_ONCE_NUM_OPTION(slam_openvr_groundtruth_device, "SLAM_OPENVR_GROUNDTRUTH_DEVICE", 0)
DEBUG_GET_ONCE_NUM_OPTION(slam_prediction_type, "SLAM_PREDICTION_TYPE", long(SLAM_PRED_DEAD_RECKONING))
DEBUG_GET_ONCE_OPTION(slam_record_path, "SLAM_RECORD_PATH", nullptr)
DEBUG_GET_ONCE_BOOL_OPTION(slam_write_csvs, "SLAM_WRITE_CSVS", false)
DEBUG_GET_ONCE_OPTION(slam_csv_path, "SLAM_CSV_PATH", "evaluation/")
DEBUG_GET_ONCE_BOOL_OPTION(slam_timing_stat, "SLAM_TIMING_STAT", true)
DEBUG_GET_ONCE_BOOL_OPTION(slam_features_stat, "SLAM_FEATURES_STAT", true)
// Size limit in MB of the recording of the tracked points and motion samples, see t_slam_recorder.hpp; 0 turns it off.
DEBUG_GET_ONCE_NUM_OPTION(slam_numbers_mb, "SLAM_NUMBERS_MB", 100)
DEBUG_GET_ONCE_NUM_OPTION(slam_cam_count, "SLAM_CAM_COUNT", 2)

//! Namespace for the interface to the external SLAM tracking system
namespace xrt::auxiliary::tracking::slam {
constexpr int UI_TIMING_POSE_COUNT = 192;
constexpr int UI_FEATURES_POSE_COUNT = 192;
constexpr int UI_GTDIFF_POSE_COUNT = 192;

using os::Mutex;
using std::deque;
using std::ifstream;
using std::make_shared;
using std::map;
using std::ofstream;
using std::ostream;
using std::pair;
using std::shared_ptr;
using std::string;
using std::to_string;
using std::unique_lock;
using std::vector;
using std::filesystem::create_directories;
using Trajectory = map<timepoint_ns, xrt_pose>;
using timing_sample = vector<timepoint_ns>;

using xrt::auxiliary::math::RelationHistory;


/*
 *
 * CSV Writers
 *
 */

ostream &
operator<<(ostream &os, const xrt_pose_sample &s)
{
	timepoint_ns ts = s.timestamp_ns;
	xrt_vec3 p = s.pose.position;
	xrt_quat r = s.pose.orientation;
	os << ts << ",";
	os << p.x << "," << p.y << "," << p.z << ",";
	os << r.w << "," << r.x << "," << r.y << "," << r.z << CSV_EOL;
	return os;
}

ostream &
operator<<(ostream &os, const timing_sample &timestamps)
{
	for (const timepoint_ns &ts : timestamps) {
		string delimiter = &ts != &timestamps.back() ? "," : CSV_EOL;
		os << ts << delimiter;
	}
	return os;
}

struct feature_count_sample
{
	timepoint_ns ts;
	vector<int> counts;
};

ostream &
operator<<(ostream &os, const feature_count_sample &s)
{
	os << s.ts;
	for (int count : s.counts) {
		os << "," << count;
	}
	os << CSV_EOL;
	return os;
}

//! Writes a CSV file for a particular row type
template <typename RowType> class CSVWriter
{
public:
	bool enabled; // Modified through UI

protected:
	vector<string> column_names;

private:
	string directory;
	string filename;
	ofstream file;
	bool created = false;
	Mutex mutex;

	void
	create()
	{
		create_directories(directory);
		file = ofstream{directory + "/" + filename};
		file << "#";
		for (const string &col : column_names) {
			string delimiter = &col != &column_names.back() ? "," : CSV_EOL;
			file << col << delimiter;
		}
		file << std::fixed << std::setprecision(CSV_PRECISION);
	}

public:
	CSVWriter(const string &dir, const string &fn, bool e, const vector<string> &cn = {})
	    : enabled(e), column_names(cn), directory(dir), filename(fn)
	{}

	virtual ~CSVWriter() {}

	void
	push(const RowType &row)
	{
		unique_lock lock(mutex);

		if (!enabled) {
			return;
		}

		if (!created) {
			created = true;
			create();
		}

		file << row;
	}
};

//! Writes poses and their timestamps to a CSV file
struct TrajectoryWriter : public CSVWriter<xrt_pose_sample>
{
	TrajectoryWriter(const string &dir, const string &fn, bool e) : CSVWriter<xrt_pose_sample>(dir, fn, e)
	{
		column_names = {"timestamp [ns]", "p_RS_R_x [m]", "p_RS_R_y [m]", "p_RS_R_z [m]",
		                "q_RS_w []",      "q_RS_x []",    "q_RS_y []",    "q_RS_z []"};
	}
};

//! Writes timestamps measured when estimating a new pose by the SLAM system
struct TimingWriter : public CSVWriter<timing_sample>
{
	TimingWriter(const string &dir, const string &fn, bool e, const vector<string> &cn)
	    : CSVWriter<timing_sample>(dir, fn, e, cn)
	{}
	void
	set_columns(const vector<string> &columns)
	{
		column_names = columns;
	}
};

//! Writes feature information specific to a particular estimated pose
struct FeaturesWriter : public CSVWriter<feature_count_sample>
{
	FeaturesWriter(const string &dir, const string &fn, bool e, size_t cam_count)
	    : CSVWriter<feature_count_sample>(dir, fn, e)
	{
		column_names.push_back("timestamp");
		for (size_t i = 0; i < cam_count; i++) {
			column_names.push_back("cam" + to_string(i) + " feature count");
		}
	}
};

/*!
 * Main implementation of @ref xrt_tracked_slam. This is an adapter class for
 * SLAM tracking that wraps an external SLAM implementation.
 *
 * @implements xrt_tracked_slam
 * @implements xrt_frame_node
 * @implements xrt_frame_sink
 * @implements xrt_imu_sink
 * @implements xrt_pose_sink
 */
struct TrackerSlam
{
	// Backend replacement excludes users; camera and IMU submission may run concurrently.
	std::shared_mutex backend_mutex;
	// Protect pose history and prediction/filter state without holding it during queue pushes.
	std::mutex state_mutex;
	vit_config system_config{};
	t_slam_calibration calibration{};
	bool use_driver_calibration = false;
	xrt_vec3 next_sensor_offset{}; //!< @see t_slam_set_sensor_offset
	xrt_vec3 sensor_offset{};      //!< The one that the running tracker was made with
	bool started = false;
	bool backend_recreate = false;

	struct xrt_tracked_slam base = {};
	struct xrt_frame_node node = {};       //!< Will be called on destruction
	struct t_vit_bundle vit;               //!< VIT system function pointers
	struct vit_tracker_extension_set exts; //!< VIT tracker supported extensions
	struct vit_tracker *tracker;           //!< Pointer to the tracker created by the loaded VIT system;

	struct xrt_slam_sinks sinks = {};                            //!< Pointers to the sinks below
	struct xrt_frame_sink cam_sinks[XRT_TRACKING_MAX_SLAM_CAMS]; //!< Sends camera frames to the SLAM system
	struct xrt_imu_sink imu_sink = {};                           //!< Sends imu samples to the SLAM system
	struct xrt_pose_sink gt_sink = {};                           //!< Register groundtruth trajectory for stats
	struct xrt_device_masks_sink hand_masks_sink = {};           //!< Register latest hand masks to ignore
	struct xrt_device_masks_sink controller_masks_sink = {};     //!< Register latest controller masks to ignore

	bool submit;        //!< Whether to submit data pushed to sinks to the SLAM tracker
	uint32_t cam_count; //!< Number of cameras used for tracking

	struct u_var_button reset_state_btn; //!< Reset tracker state button

	enum u_logging_level log_level; //!< Logging level for the SLAM tracker, set by SLAM_LOG var

	struct xrt_slam_sinks *euroc_recorder; //!< EuRoC dataset recording sinks
	struct openvr_tracker *ovr_tracker;    //!< OpenVR lighthouse tracker

	// Used mainly for checking that the timestamps come in order
	timepoint_ns last_imu_ts;         //!< Last received IMU sample timestamp
	vector<timepoint_ns> last_cam_ts; //!< Last received image timestamp per cam

	struct xrt_device_masks_sample last_hand_masks;       //!< Last received hand masks info
	Mutex last_hand_masks_mutex;                          //!< Mutex for @ref last_hand_masks
	struct xrt_device_masks_sample last_controller_masks; //!< Last received hand masks info
	Mutex last_controller_masks_mutex;                    //!< Mutex for @ref last_controller_masks

	// Prediction

	//! Type of prediction to use
	t_slam_prediction_type pred_type;
	u_var_combo pred_combo;         //!< UI combo box to select @ref pred_type
	RelationHistory slam_rels{};    //!< A history of relations produced purely from external SLAM tracker data
	t_pose_blend blend{};           //!< Fades in what a new SLAM sample changes about the predicted pose

	//! Steadies each SLAM sample with the motion sensor's own path. Used with @ref SLAM_PRED_DEAD_RECKONING only.
	HeadFilter head_filter{};
	vector<HeadFilter::Imu> head_filter_imu{}; //!< Kept to not allocate for every sample

	//! What the head filter did, for the log.
	struct
	{
		timepoint_ns start_ns = 0;
		int count = 0;
		int followed = 0;
		int started = 0;
		vector<float> difference_mm{};
	} head_filter_log;

	//! What new SLAM samples change about the predicted pose while the head is nearly still, for the log.
	struct
	{
		timepoint_ns start_ns = 0;
		int count = 0;
		int over_2mm = 0;
		double sum_mm = 0;
		double max_mm = 0;
		xrt_vec3 sum_m{}; //!< Signed, so what is left of it is an error that always points the same way
	} still_steps;
	std::atomic<float> corrections_per_minute = NAN; //!< From @ref still_steps, of the last window

	//! Pictures of the first two cameras in the time of @ref still_steps, and in how many something was masked.
	struct
	{
		std::atomic<int> total{0}, controllers{0}, forearms{0};
	} front_pictures;

	//! What Basalt knows besides the pose, summed up for the log.
	struct
	{
		timepoint_ns start_ns = 0;
		int pictures = 0;
		int keyframes = 0;
		struct
		{
			int64_t points = 0, known = 0;
			double sum_x = 0, sum_y = 0, sum_sq = 0;
		} cams[XRT_TRACKING_MAX_SLAM_CAMS];
	} numbers;
	std::unique_ptr<SlamRecorder> recorder; //!< Null when off
	MovingPictures moving_pictures;         //!< Screens, which must not be followed. Has its own lock

	//! With pictures, while the user records.
	std::shared_ptr<SlamRecorder> recording;
	std::mutex recording_mutex;    //!< Only for the pointer
	std::thread recording_closing; //!< Writes the rest of the last one

	std::shared_ptr<SlamRecorder>
	current_recording()
	{
		std::lock_guard lock(recording_mutex);
		return recording;
	}
	int dbg_pred_every = 1;         //!< Skip X SLAM poses so that you get tracked mostly by the prediction algo
	int dbg_pred_counter = 0;       //!< SLAM pose counter for prediction debugging
	struct os_mutex lock_ff;        //!< Lock for gyro_ff and accel_ff.
	struct m_ff_vec3_f32 *gyro_ff;  //!< Last gyroscope samples
	struct m_ff_vec3_f32 *accel_ff; //!< Last accelerometer samples
	vector<u_sink_debug> ui_sink;   //!< Sink to display frames in UI of each camera

	//! Used to correct accelerometer measurements when integrating into the prediction.
	//! @todo Should be automatically computed instead of required to be filled manually through the UI.
	xrt_vec3 gravity_correction{0, 0, -MATH_GRAVITY_M_S2};

	struct xrt_space_relation last_rel = XRT_SPACE_RELATION_ZERO; //!< Last reported/tracked pose
	timepoint_ns last_ts;                                         //!< Last reported/tracked pose timestamp

	//! Filters are used to smooth out the resulting trajectory
	struct
	{
		// Moving average filter
		bool use_moving_average_filter = false;
		//! Time window in ms take the average on.
		//! Increasing it smooths out the tracking at the cost of adding delay.
		double window = 66;
		struct m_ff_vec3_f32 *pos_ff; //! Predicted positions fifo
		struct m_ff_vec3_f32 *rot_ff; //! Predicted rotations fifo (only xyz components, w is inferred)

		// Exponential smoothing filter
		bool use_exponential_smoothing_filter = false;
		float alpha = 0.1; //!< How much should we lerp towards the @p target value on each update
		struct xrt_space_relation last = XRT_SPACE_RELATION_ZERO;   //!< Last filtered relation
		struct xrt_space_relation target = XRT_SPACE_RELATION_ZERO; //!< Target relation

		// One euro filter
		bool use_one_euro_filter = false;
		m_filter_euro_vec3 pos_oe;     //!< One euro position filter
		m_filter_euro_quat rot_oe;     //!< One euro rotation filter
		const float min_cutoff = M_PI; //!< Default minimum cutoff frequency
		const float min_dcutoff = 1;   //!< Default minimum cutoff frequency for the derivative
		const float beta = 0.16;       //!< Default speed coefficient

	} filter;

	// Stats and metrics

	// CSV writers for offline analysis (using pointers because of container_of)
	TimingWriter *slam_times_writer;      //!< Timestamps of the pipeline for performance analysis
	FeaturesWriter *slam_features_writer; //!< Feature tracking information for analysis
	TrajectoryWriter *slam_traj_writer;   //!< Estimated poses from the SLAM system
	TrajectoryWriter *pred_traj_writer;   //!< Predicted poses
	TrajectoryWriter *filt_traj_writer;   //!< Predicted and filtered poses

	//! Tracker timing info for performance evaluation
	struct
	{
		bool enabled = false;               //!< Whether the timing extension is enabled
		float dur_ms[UI_TIMING_POSE_COUNT]; //!< Timing durations in ms
		int idx = 0;                        //!< Index of latest entry in @p dur_ms
		u_var_combo start_ts;               //!< UI combo box to select initial timing measurement
		u_var_combo end_ts;                 //!< UI combo box to select final timing measurement
		int start_ts_idx;                   //!< Selected initial timing measurement in @p start_ts
		int end_ts_idx;                     //!< Selected final timing measurement in @p end_ts
		struct u_var_timing ui;             //!< Realtime UI for tracker durations
		vector<string> columns;             //!< Column names of the measured timestamps
		string joined_columns;              //!< Column names as a null separated string
		struct u_var_button enable_btn;     //!< Toggle tracker timing reports
		vector<double> log_sum_ms;          //!< Time in each step since the last log line
		vector<double> log_max_ms;          //!< Longest time in each step since the last log line
		int log_count = 0;                  //!< Poses since the last log line
		timepoint_ns log_ns = 0;            //!< When the last log line was written
	} timing;

	//! Tracker feature tracking info
	struct Features
	{
		struct FeatureCounter
		{
			//! Feature count for each frame timestamp for this camera.
			//! @note Harmless race condition over this as the UI might read this while it's being written
			deque<pair<timepoint_ns, int>> entries{};

			//! Persistently stored camera name for display in the UI
			string cam_name;

			void
			addFeatureCount(timepoint_ns ts, int count)
			{
				entries.emplace_back(ts, count);
				if (entries.size() > UI_FEATURES_POSE_COUNT) {
					entries.pop_front();
				}
			}
		};

		vector<FeatureCounter> fcs; //!< Store feature count info for each camera
		u_var_curves fcs_ui;        //!< Display of `fcs` in UI

		bool enabled = false;           //!< Whether the features extension is enabled
		//! Features of the latest pose; total is -1 when unknown. Under state_mutex.
		t_slam_features last = {0, -1, 0, {}};
		struct u_var_button enable_btn; //!< Toggle extension
	} features;

	//! Ground truth related fields
	struct
	{
		Trajectory *trajectory;               //!< Empty if we've not received groundtruth
		xrt_pose origin;                      //!< First ground truth pose
		float diffs_mm[UI_GTDIFF_POSE_COUNT]; //!< Positional error wrt ground truth
		int diff_idx = 0;                     //!< Index of last error in @p diffs_mm
		struct u_var_timing diff_ui;          //!< Realtime UI for positional error
		bool override_tracking = false;       //!< Force the tracker to report gt poses instead
	} gt;
};


/*
 *
 * Timing functionality
 *
 */

static void
timing_ui_setup(TrackerSlam &t)
{
	t.timing.enabled = false;

	u_var_add_ro_raw_text(&t, "\nTracker timing", "Tracker timing");

	// Setup toggle button
	static const char *msg[2] = {"[OFF] Enable timing", "[ON] Disable timing"};
	u_var_button_cb cb = [](void *t_ptr) {
		TrackerSlam *t = (TrackerSlam *)t_ptr;
		std::unique_lock backend_lock(t->backend_mutex);
		std::lock_guard lock(t->state_mutex);
		if (t->tracker == nullptr)
			return;
		u_var_button &btn = t->timing.enable_btn;
		bool e = !t->timing.enabled;
		vit_result_t vres = t->vit.tracker_enable_extension(t->tracker, VIT_TRACKER_EXTENSION_POSE_TIMING, e);
		if (vres != VIT_SUCCESS) {
			U_LOG_IFL_E(t->log_level, "Failed to set tracker timing extension");
			return;
		}
		t->timing.enabled = e;
		snprintf(btn.label, sizeof(btn.label), "%s", msg[e]);
	};
	t.timing.enable_btn.cb = cb;
	t.timing.enable_btn.disabled = !t.exts.has_pose_timing;
	t.timing.enable_btn.ptr = &t;
	u_var_add_button(&t, &t.timing.enable_btn, msg[t.timing.enabled]);

	// We provide two timing columns by default, even if there is no extension support
	t.timing.columns = {"sampled", "received_by_monado"};

	// Only fill the timing columns if the tracker supports pose timing
	if (t.exts.has_pose_timing) {
		vit_tracker_timing_titles titles = {};
		vit_result_t vres = t.vit.tracker_get_timing_titles(t.tracker, &titles);
		if (vres != VIT_SUCCESS) {
			SLAM_ERROR("Failed to get timing titles from tracker");
			return;
		}

		// Copies the titles locally.
		std::vector<std::string> cols(titles.titles, titles.titles + titles.count);

		t.timing.columns.insert(t.timing.columns.begin() + 1, cols.begin(), cols.end());
	}

	// Construct null-separated array of options for the combo box
	using namespace std::string_literals;
	t.timing.joined_columns = "";
	for (const string &name : t.timing.columns) {
		t.timing.joined_columns += name + "\0"s;
	}
	t.timing.joined_columns += "\0"s;

	t.timing.start_ts.count = t.timing.columns.size();
	t.timing.start_ts.options = t.timing.joined_columns.c_str();
	t.timing.start_ts.value = &t.timing.start_ts_idx;
	t.timing.start_ts_idx = 0;
	u_var_add_combo(&t, &t.timing.start_ts, "Start timestamp");

	t.timing.end_ts.count = t.timing.columns.size();
	t.timing.end_ts.options = t.timing.joined_columns.c_str();
	t.timing.end_ts.value = &t.timing.end_ts_idx;
	t.timing.end_ts_idx = t.timing.columns.size() - 1;
	u_var_add_combo(&t, &t.timing.end_ts, "End timestamp");

	t.timing.ui.values.data = t.timing.dur_ms;
	t.timing.ui.values.length = UI_TIMING_POSE_COUNT;
	t.timing.ui.values.index_ptr = &t.timing.idx;
	t.timing.ui.reference_timing = 16.6;
	t.timing.ui.center_reference_timing = true;
	t.timing.ui.range = t.timing.ui.reference_timing;
	t.timing.ui.dynamic_rescale = true;
	t.timing.ui.unit = "ms";
	u_var_add_f32_timing(&t, &t.timing.ui, "External tracker times");
}

//! Logs where the time of a camera frame goes, from its exposure until the pose is received here.
static void
timing_log(TrackerSlam &t, const vector<timepoint_ns> &tss)
{
	constexpr timepoint_ns PERIOD_NS = 30LL * U_TIME_1S_IN_NS;
	auto &g = t.timing;
	if (tss.size() != g.columns.size()) {
		return;
	}
	if (g.log_sum_ms.size() != tss.size()) {
		g.log_sum_ms.assign(tss.size(), 0);
		g.log_max_ms.assign(tss.size(), 0);
	}
	for (size_t i = 1; i < tss.size(); i++) {
		double ms = (double)(tss[i] - tss[i - 1]) / U_TIME_1MS_IN_NS;
		g.log_sum_ms[i] += ms;
		g.log_max_ms[i] = std::max(g.log_max_ms[i], ms);
	}
	g.log_sum_ms[0] += (double)(tss.back() - tss.front()) / U_TIME_1MS_IN_NS;
	g.log_count++;

	timepoint_ns now = tss.back();
	if (g.log_ns == 0) {
		g.log_ns = now;
	}
	if (now - g.log_ns < PERIOD_NS) {
		return;
	}
	std::ostringstream line;
	line << std::fixed << std::setprecision(1);
	for (size_t i = 1; i < tss.size(); i++) {
		// Steps that take no time only make the line longer.
		if (g.log_max_ms[i] >= 0.5) {
			line << " " << g.columns[i] << "=" << g.log_sum_ms[i] / g.log_count << "/" << g.log_max_ms[i];
		}
	}
	// Always, because the default level of this tracker and of the log is warning.
	U_LOG_IFL_I(U_LOGGING_INFO, "Head tracking steps over %.0f s: poses=%d total_ms=%.1f, each average/longest ms:%s",
	            (double)(now - g.log_ns) / U_TIME_1S_IN_NS, g.log_count, g.log_sum_ms[0] / g.log_count,
	            line.str().c_str());
	std::fill(g.log_sum_ms.begin(), g.log_sum_ms.end(), 0);
	std::fill(g.log_max_ms.begin(), g.log_max_ms.end(), 0);
	g.log_count = 0;
	g.log_ns = now;
}

//! Updates timing UI with info from a computed pose and returns that info
static vector<timepoint_ns>
timing_ui_push(TrackerSlam &t, const vit_pose_t *pose, int64_t ts)
{
	timepoint_ns now = os_monotonic_get_ns();
	vector<timepoint_ns> tss = {ts, now};

	// Add extra timestamps if the SLAM tracker provides them
	if (t.timing.enabled) {
		vit_pose_timing timing;
		vit_result_t vres = t.vit.pose_get_timing(pose, &timing);
		if (vres != VIT_SUCCESS) {
			// Even if the timing is enabled, some of the poses already in the queue won't have it enabled.
			if (vres != VIT_ERROR_NOT_ENABLED) {
				SLAM_ERROR("Failed to get pose timing");
			}

			return {};
		}

		std::vector<int64_t> data(timing.timestamps, timing.timestamps + timing.count);
		tss.insert(tss.begin() + 1, data.begin(), data.end());

		// The two timestamps to compare in the graph
		timepoint_ns start = tss.at(t.timing.start_ts_idx);
		timepoint_ns end = tss.at(t.timing.end_ts_idx);

		// Push to the UI graph
		float tss_ms = (end - start) / U_TIME_1MS_IN_NS;
		t.timing.idx = (t.timing.idx + 1) % UI_TIMING_POSE_COUNT;
		t.timing.dur_ms[t.timing.idx] = tss_ms;
		constexpr float a = 1.0f / UI_TIMING_POSE_COUNT; // Exponential moving average
		t.timing.ui.reference_timing = (1 - a) * t.timing.ui.reference_timing + a * tss_ms;

		timing_log(t, tss);
	}

	return tss;
}


/*
 *
 * Feature information functionality
 *
 */

static void
features_ui_setup(TrackerSlam &t)
{
	t.features.enabled = false;

	u_var_add_ro_raw_text(&t, "\nTracker features", "Tracker features");

	// Setup toggle button
	static const char *msg[2] = {"[OFF] Enable features info", "[ON] Disable features info"};
	u_var_button_cb cb = [](void *t_ptr) {
		TrackerSlam *t = (TrackerSlam *)t_ptr;
		std::unique_lock backend_lock(t->backend_mutex);
		std::lock_guard lock(t->state_mutex);
		if (t->tracker == nullptr)
			return;
		u_var_button &btn = t->features.enable_btn;
		bool e = !t->features.enabled;
		vit_result_t vres = t->vit.tracker_enable_extension(t->tracker, VIT_TRACKER_EXTENSION_POSE_FEATURES, e);
		if (vres != VIT_SUCCESS) {
			U_LOG_IFL_E(t->log_level, "Failed to set tracker features extension");
			return;
		}
		t->features.enabled = e;
		snprintf(btn.label, sizeof(btn.label), "%s", msg[e]);
	};
	t.features.enable_btn.cb = cb;
	t.features.enable_btn.disabled = !t.exts.has_pose_features;
	t.features.enable_btn.ptr = &t;
	u_var_add_button(&t, &t.features.enable_btn, msg[t.features.enabled]);

	// Setup graph
	u_var_curve_getter getter = [](void *fs_ptr, int i) -> u_var_curve_point {
		auto *fs = (TrackerSlam::Features::FeatureCounter *)fs_ptr;
		timepoint_ns now = os_monotonic_get_ns();

		size_t size = fs->entries.size();
		if (size == 0) {
			return {0, 0};
		}

		int last_idx = size - 1;
		if (i > last_idx) {
			i = last_idx;
		}

		auto [ts, count] = fs->entries.at(last_idx - i);
		return {time_ns_to_s(now - ts), double(count)};
	};

	t.features.fcs_ui.curve_count = t.cam_count;
	t.features.fcs_ui.xlabel = "Last seconds";
	t.features.fcs_ui.ylabel = "Number of features";

	t.features.fcs.resize(t.cam_count);
	for (uint32_t i = 0; i < t.cam_count; ++i) {
		auto &fc = t.features.fcs[i];
		fc.cam_name = "Cam" + to_string(i);

		auto &fc_ui = t.features.fcs_ui.curves[i];
		fc_ui.count = UI_FEATURES_POSE_COUNT;
		fc_ui.data = &fc;
		fc_ui.getter = getter;
		fc_ui.label = fc.cam_name.c_str();
	}

	u_var_add_curves(&t, &t.features.fcs_ui, "Feature count");
}

static vector<int>
features_ui_push(TrackerSlam &t, const vit_pose_t *pose, int64_t ts)
{
	if (!t.features.enabled) {
		return {};
	}

	// Push to the UI graph
	vector<int> fcs{};
	for (uint32_t i = 0; i < t.cam_count; ++i) {
		vit_pose_features features = {};
		vit_result_t vres = t.vit.pose_get_features(pose, i, &features);
		if (vres != VIT_SUCCESS) {
			// Even if the features are enabled, some of the poses already in the queue won't have it
			// enabled.
			if (vres != VIT_ERROR_NOT_ENABLED) {
				SLAM_ERROR("Failed to get pose features for camera %u", i);
			}

			return {};
		}

		t.features.fcs.at(i).addFeatureCount(ts, features.count);
		fcs.push_back(features.count);
	}

	return fcs;
}

/*
 *
 * Ground truth functionality
 *
 */

//! Gets an interpolated groundtruth pose (if available) at a specified timestamp
static xrt_pose
get_gt_pose_at(const Trajectory &gt, timepoint_ns ts)
{
	if (gt.empty()) {
		return XRT_POSE_IDENTITY;
	}

	Trajectory::const_iterator rit = gt.upper_bound(ts);

	if (rit == gt.begin()) { // Too far in the past, return first gt pose
		return gt.begin()->second;
	}

	if (rit == gt.end()) { // Too far in the future, return last gt pose
		return std::prev(gt.end())->second;
	}

	Trajectory::const_iterator lit = std::prev(rit);

	const auto &[lts, lpose] = *lit;
	const auto &[rts, rpose] = *rit;

	float t = double(ts - lts) / double(rts - lts);
	SLAM_DASSERT_(0 <= t && t <= 1);

	xrt_pose res{};
	math_quat_slerp(&lpose.orientation, &rpose.orientation, t, &res.orientation);
	res.position = m_vec3_lerp(lpose.position, rpose.position, t);
	return res;
}

//! Converts a pose from the tracker to ground truth
static struct xrt_pose
xr2gt_pose(const xrt_pose &gt_origin, const xrt_pose &xr_pose)
{
	//! @todo Right now this is hardcoded for Basalt and the EuRoC vicon datasets
	//! groundtruth and ignores orientation. Applies a fixed transformation so
	//! that the tracked and groundtruth trajectories origins and general motion
	//! match. The usual way of evaluating trajectory errors in SLAM requires to
	//! first align the trajectories through a non-linear optimization (e.g. gauss
	//! newton) so that they are as similar as possible. For this you need the
	//! entire tracked trajectory to be known beforehand, which makes it not
	//! suitable for reporting an error metric in realtime. See this 2-page paper
	//! for more info on trajectory alignment:
	//! https://ylatif.github.io/movingsensors/cameraReady/paper07.pdf

	xrt_vec3 pos = xr_pose.position;
	xrt_quat z180{0, 0, 1, 0};
	math_quat_rotate_vec3(&z180, &pos, &pos);
	math_quat_rotate_vec3(&gt_origin.orientation, &pos, &pos);
	pos += gt_origin.position;

	return {XRT_QUAT_IDENTITY, pos};
}

//! The inverse of @ref xr2gt_pose.
static struct xrt_pose
gt2xr_pose(const xrt_pose &gt_origin, const xrt_pose &gt_pose)
{
	xrt_vec3 pos = gt_pose.position;
	pos -= gt_origin.position;
	xrt_quat gt_origin_orientation_inv = gt_origin.orientation;
	math_quat_invert(&gt_origin_orientation_inv, &gt_origin_orientation_inv);
	math_quat_rotate_vec3(&gt_origin_orientation_inv, &pos, &pos);
	xrt_quat zn180{0, 0, -1, 0};
	math_quat_rotate_vec3(&zn180, &pos, &pos);

	return {XRT_QUAT_IDENTITY, pos};
}

static void
gt_ui_setup(TrackerSlam &t)
{
	u_var_add_ro_raw_text(&t, "\nTracker groundtruth", "Tracker groundtruth");
	t.gt.diff_ui.values.data = t.gt.diffs_mm;
	t.gt.diff_ui.values.length = UI_GTDIFF_POSE_COUNT;
	t.gt.diff_ui.values.index_ptr = &t.gt.diff_idx;
	t.gt.diff_ui.reference_timing = 0;
	t.gt.diff_ui.center_reference_timing = true;
	t.gt.diff_ui.range = 100; // 10cm
	t.gt.diff_ui.dynamic_rescale = true;
	t.gt.diff_ui.unit = "mm";
	u_var_add_f32_timing(&t, &t.gt.diff_ui, "Tracking absolute error");
}

static void
gt_ui_push(TrackerSlam &t, timepoint_ns ts, xrt_pose tracked_pose)
{
	if (t.gt.trajectory->empty()) {
		return;
	}

	xrt_pose gt_pose = get_gt_pose_at(*t.gt.trajectory, ts);
	xrt_pose xr_pose = xr2gt_pose(t.gt.origin, tracked_pose);

	float len_mm = m_vec3_len(xr_pose.position - gt_pose.position) * 1000;
	t.gt.diff_idx = (t.gt.diff_idx + 1) % UI_GTDIFF_POSE_COUNT;
	t.gt.diffs_mm[t.gt.diff_idx] = len_mm;
	constexpr float a = 1.0f / UI_GTDIFF_POSE_COUNT; // Exponential moving average
	t.gt.diff_ui.reference_timing = (1 - a) * t.gt.diff_ui.reference_timing + a * len_mm;
}

/*
 *
 * Tracker functionality
 *
 */

//! Logs how much new samples move the predicted pose while the head is nearly still.
static void
still_steps_log(TrackerSlam &t, const xrt_space_relation &before, const xrt_space_relation &after, timepoint_ns ts)
{
	// As the turns of the forearm masks, see U_TUNE_FOREARM_MASKS: a line is about one turn.
	constexpr timepoint_ns PERIOD_NS = 20LL * U_TIME_1S_IN_NS;
	constexpr float STILL_M_S = 0.15f;
	constexpr float STILL_RAD_S = 0.26f;
	auto &g = t.still_steps;
	if (g.start_ns == 0) {
		g.start_ns = ts;
	}
	const bool ends = ts / PERIOD_NS != g.start_ns / PERIOD_NS;
	if (!ends && m_vec3_len(after.linear_velocity) < STILL_M_S && m_vec3_len(after.angular_velocity) < STILL_RAD_S) {
		xrt_vec3 step = before.pose.position - after.pose.position;
		double mm = m_vec3_len(step) * 1000.0;
		g.sum_m += step;
		g.count++;
		g.over_2mm += mm > 2.0;
		g.sum_mm += mm;
		g.max_mm = std::max(g.max_mm, mm);
	}
	if (!ends) {
		return;
	}
	const int front = t.front_pictures.total.exchange(0);
	const int controllers = t.front_pictures.controllers.exchange(0);
	const int forearms = t.front_pictures.forearms.exchange(0);
	if (g.count > 0) {
		// Always, because the default level of the log is warning.
		U_LOG_IFL_I(U_LOGGING_INFO,
		            "Head corrections while nearly still over %.0f s: count=%d average_mm=%.2f same_way_mm=%.2f "
		            "over_2mm=%d longest_mm=%.1f, %s. Front pictures=%d with controllers masked=%d with "
		            "forearms masked=%d",
		            (double)(ts - g.start_ns) / U_TIME_1S_IN_NS, g.count, g.sum_mm / g.count,
		            m_vec3_len(g.sum_m) * 1000.0 / g.count, g.over_2mm, g.max_mm,
		            u_tune_on(U_TUNE_BLEND) ? "blended in" : "shown at once", front, controllers,
		            forearms);
	}
	// At 30 samples a second. Of three seconds or less nothing can be said.
	t.corrections_per_minute = g.count > 90 ? g.over_2mm * 60.0f * 30.0f / g.count : NAN;
	g = {};
	g.start_ns = ts;
}

//! A new sample replaces the one that predictions start from: fade the difference in instead of showing it at once.
static void
blend_new_sample(TrackerSlam &t,
                 const xrt_space_relation &old_rel,
                 int64_t old_ts,
                 const xrt_vec3 &old_gyro_bias,
                 const xrt_vec3 &old_accel_bias,
                 const xrt_space_relation &new_rel,
                 int64_t new_ts)
{
	// Compare the two where both rest on the same IMU samples: at the newest one.
	timepoint_ns ts = t.last_imu_ts;
	if (t.pred_type != SLAM_PRED_DEAD_RECKONING || new_ts <= old_ts || ts <= new_ts ||
	    ts - old_ts > 500 * U_TIME_1MS_IN_NS) {
		t_pose_blend_reset(&t.blend);
		return;
	}
	xrt_space_relation before{};
	xrt_space_relation after{};
	os_mutex_lock(&t.lock_ff);
	const xrt_vec3 gyro_bias = t.head_filter.gyro_bias();
	const xrt_vec3 accel_bias = t.head_filter.accel_bias();
	t_apply_dead_reckoning_with_bias(t.gyro_ff, t.accel_ff, &t.gravity_correction, &old_gyro_bias, &old_accel_bias, ts,
	                                 &old_rel, old_ts, &before);
	t_apply_dead_reckoning_with_bias(t.gyro_ff, t.accel_ff, &t.gravity_correction, &gyro_bias, &accel_bias, ts,
	                                 &new_rel, new_ts, &after);
	os_mutex_unlock(&t.lock_ff);
	still_steps_log(t, before, after, ts);
	if (u_tune_on(U_TUNE_BLEND)) {
		t.blend.tau_still_s = u_tune_get(U_TUNE_BLEND_MS) / 1000.0;
		t_pose_blend_update(&t.blend, &before, &after, ts);
	} else {
		t_pose_blend_reset(&t.blend);
	}
}

//! Every half minute, how far the tracker's poses were from the motion sensor's path.
static void
head_filter_log(TrackerSlam &t, HeadFilter::Result result, timepoint_ns ts)
{
	constexpr timepoint_ns PERIOD_NS = 30LL * U_TIME_1S_IN_NS;

	auto &g = t.head_filter_log;
	if (g.start_ns == 0 || ts < g.start_ns) {
		g = {};
		g.start_ns = ts;
	}
	g.count++;
	g.started += result == HeadFilter::Result::STARTED;
	g.followed += result == HeadFilter::Result::FOLLOWED;
	if (result == HeadFilter::Result::FILTERED) {
		g.difference_mm.push_back((float)(t.head_filter.last_difference() * 1000.0));
	}
	if (ts - g.start_ns < PERIOD_NS) {
		return;
	}
	if (!g.difference_mm.empty()) {
		std::sort(g.difference_mm.begin(), g.difference_mm.end());
		size_t n = g.difference_mm.size();
		const xrt_vec3 bg = t.head_filter.gyro_bias();
		const xrt_vec3 ba = t.head_filter.accel_bias();
		// Always, because the default level of the log is warning.
		U_LOG_IFL_I(U_LOGGING_INFO,
		            "Head filter over %.0f s: count=%d typical_mm=%.2f p95_mm=%.2f longest_mm=%.1f followed=%d "
		            "started=%d gyro_bias=(%.4f %.4f %.4f) accel_bias=(%.3f %.3f %.3f)",
		            (double)(ts - g.start_ns) / U_TIME_1S_IN_NS, g.count, g.difference_mm[n / 2],
		            g.difference_mm[n * 95 / 100], g.difference_mm[n - 1], g.followed, g.started, bg.x, bg.y,
		            bg.z, ba.x, ba.y, ba.z);
	}
	g = {};
	g.start_ns = ts;
}

//! Steady a new sample of the tracker with the motion sensor's samples since the last one.
static void
steady_new_sample(TrackerSlam &t, int64_t last_ts, int64_t new_ts, xrt_space_relation *inout_rel)
{
	auto &imu = t.head_filter_imu;
	imu.clear();
	os_mutex_lock(&t.lock_ff);
	uint64_t ts = 0;
	// Newest first: skip what is newer than the first one at or after the new sample.
	for (size_t i = 0; m_ff_vec3_f32_get_timestamp(t.gyro_ff, i, &ts) && ts != 0 && (int64_t)ts > last_ts; i++) {
		if ((int64_t)ts >= new_ts) {
			imu.clear();
		}
		HeadFilter::Imu s{(timepoint_ns)ts, {}, {}};
		uint64_t accel_ts = 0;
		m_ff_vec3_f32_get(t.gyro_ff, i, &s.gyro, &ts);
		m_ff_vec3_f32_get(t.accel_ff, i, &s.accel, &accel_ts);
		imu.push_back(s);
	}
	os_mutex_unlock(&t.lock_ff);
	std::reverse(imu.begin(), imu.end());

	auto result = t.head_filter.sample(new_ts, imu.data(), imu.size(), t.gravity_correction, inout_rel);
	head_filter_log(t, result, new_ts);
}

//! Record and log what Basalt knows besides the pose.
static void
push_numbers(TrackerSlam &t, const vit_pose_t *pose, const xrt_space_relation &rel, timepoint_ns ts)
{
	constexpr timepoint_ns PERIOD_NS = 60LL * U_TIME_1S_IN_NS;
	openrift_slam_numbers n{};
	if (!t.features.enabled || t.vit.pose_get_openrift_numbers == nullptr ||
	    !t.vit.pose_get_openrift_numbers(pose, &n)) {
		return;
	}
	t.moving_pictures.picture(ts, rel, n.points, n.point_count);
	auto &g = t.numbers;
	if (g.start_ns == 0) {
		g.start_ns = ts;
	}
	if (t.recorder) {
		// The points of every third picture are plenty for studying the cameras, and a third of the size.
		t.recorder->picture(ts, rel.pose, rel.linear_velocity, n, g.pictures % 3 == 0);
	}
	if (auto recording = t.current_recording()) {
		recording->picture(ts, rel.pose, rel.linear_velocity, n, true);
	}
	g.pictures++;
	g.keyframes += n.keyframe != 0;
	for (uint32_t i = 0; i < n.point_count; i++) {
		const openrift_slam_point &p = n.points[i];
		if (p.camera >= XRT_TRACKING_MAX_SLAM_CAMS) {
			continue;
		}
		auto &c = g.cams[p.camera];
		c.points++;
		// The backend ignores what is this far off as a wrong match.
		if (std::isfinite(p.error_x) && std::isfinite(p.error_y) && std::hypot(p.error_x, p.error_y) < 5) {
			c.known++;
			c.sum_x += p.error_x;
			c.sum_y += p.error_y;
			c.sum_sq += p.error_x * p.error_x + p.error_y * p.error_y;
		}
	}
	if (ts - g.start_ns < PERIOD_NS) {
		return;
	}
	char cams[512];
	int used = 0;
	for (uint32_t i = 0; i < t.cam_count && i < XRT_TRACKING_MAX_SLAM_CAMS; i++) {
		const auto &c = g.cams[i];
		const double k = std::max<double>(1, double(c.known));
		used += snprintf(cams + used, sizeof(cams) - used, " cam%u=%.0f/%.0f(%.2f,%.2f;%.2f)", i,
		                 double(c.points) / g.pictures, double(c.known) / g.pictures, c.sum_x / k, c.sum_y / k,
		                 std::sqrt(c.sum_sq / k));
	}
	// Always, because the default level of the log is warning.
	U_LOG_IFL_I(U_LOGGING_INFO,
	            "Head tracking estimates: accelerometer_error=(%.4f,%.4f,%.4f) gyroscope_error=(%.5f,%.5f,%.5f). "
	            "Over %.0f s: pictures=%d references=%d points/with distance(mean error x,y;rms in pixels):%s",
	            n.accel_bias[0], n.accel_bias[1], n.accel_bias[2], n.gyro_bias[0], n.gyro_bias[1], n.gyro_bias[2],
	            (double)(ts - g.start_ns) / U_TIME_1S_IN_NS, g.pictures, g.keyframes, cams);
	g = {};
	g.start_ns = ts;
}

//! Dequeue all tracked poses from the SLAM system and update prediction data with them.
static bool
flush_poses(TrackerSlam &t)
{

	vit_pose_t *pose = NULL;
	vit_result_t vres = t.vit.tracker_pop_pose(t.tracker, &pose);
	if (vres != VIT_SUCCESS) {
		SLAM_ERROR("Failed to get pose from VIT tracker");
	}

	if (pose == NULL) {
		SLAM_TRACE("No poses to flush");
		return false;
	}

	do {
		// New pose
		vit_pose_data_t data;
		vres = t.vit.pose_get_data(pose, &data);
		if (vres != VIT_SUCCESS) {
			SLAM_ERROR("Failed to get pose data from VIT tracker");
			return false;
		}

		int64_t nts = data.timestamp;

		xrt_vec3 npos{data.px, data.py, data.pz};
		xrt_quat nrot{data.ox, data.oy, data.oz, data.ow};
		xrt_vec3 nvel{data.vx, data.vy, data.vz};

		// Last relation
		xrt_space_relation lr = XRT_SPACE_RELATION_ZERO;
		int64_t lts = nts;
		bool have_previous = t.slam_rels.get_latest(&lts, &lr);
		xrt_quat lrot = lr.pose.orientation;

		double dt = time_ns_to_s(nts - lts);

		SLAM_TRACE("Dequeued SLAM pose ts=%ld p=[%f,%f,%f] r=[%f,%f,%f,%f]", //
		           nts, data.px, data.py, data.pz, data.ox, data.oy, data.oz, data.ow);

		// Compute new relation based on new pose and velocities since last pose
		xrt_space_relation rel{};
		rel.relation_flags = XRT_SPACE_RELATION_BITMASK_ALL;
		rel.pose = {nrot, npos};
		rel.linear_velocity = nvel;
		if (have_previous && dt > 0) {
			math_quat_finite_difference(&lrot, &nrot, dt, &rel.angular_velocity);
		}

		// Push to relationship history unless we are debugging prediction
		if (t.dbg_pred_counter % t.dbg_pred_every == 0) {
			const xrt_vec3 last_gyro_bias = t.head_filter.gyro_bias();
			const xrt_vec3 last_accel_bias = t.head_filter.accel_bias();
			xrt_space_relation steady = rel;
			if (t.pred_type == SLAM_PRED_DEAD_RECKONING && u_tune_on(U_TUNE_HEAD_FILTER)) {
				t.head_filter.set_strength(u_tune_get(U_TUNE_HEAD_FILTER_STRENGTH));
				steady_new_sample(t, have_previous ? lts : nts, nts, &steady);
			} else {
				t.head_filter.reset();
			}
			t.slam_rels.push(steady, nts);
			if (have_previous) {
				blend_new_sample(t, lr, lts, last_gyro_bias, last_accel_bias, steady, nts);
			}
		}
		t.dbg_pred_counter = (t.dbg_pred_counter + 1) % t.dbg_pred_every;

		push_numbers(t, pose, rel, nts);

		gt_ui_push(t, nts, rel.pose);
		t.slam_traj_writer->push({nts, rel.pose});
		xrt_pose_sample pose_sample = {nts, rel.pose};
		xrt_sink_push_pose(t.euroc_recorder->gt, &pose_sample);

		auto tss = timing_ui_push(t, pose, nts);
		t.slam_times_writer->push(tss);

		if (t.features.enabled) {
			vector feat_count = features_ui_push(t, pose, nts);
			t.slam_features_writer->push({nts, feat_count});
			if (!feat_count.empty()) {
				t_slam_features &last = t.features.last;
				last = {nts, 0, 0, {}};
				for (int c : feat_count) {
					last.total += c;
					if (last.camera_count < XRT_TRACKING_MAX_SLAM_CAMS) {
						last.per_camera[last.camera_count++] = c;
					}
				}
			}
		}

		t.vit.pose_destroy(pose);
	} while (t.vit.tracker_pop_pose(t.tracker, &pose) == VIT_SUCCESS && pose);

	return true;
}

//! From the accelerometer to the calibration's origin, see @ref t_slam_set_sensor_offset.
static void
move_to_origin(const TrackerSlam &t, xrt_space_relation *rel)
{
	if (rel->relation_flags == XRT_SPACE_RELATION_BITMASK_NONE || m_vec3_len_sqrd(t.sensor_offset) == 0) {
		return;
	}
	xrt_vec3 arm{}, swing{};
	math_quat_rotate_vec3(&rel->pose.orientation, &t.sensor_offset, &arm);
	math_vec3_cross(&rel->angular_velocity, &arm, &swing);
	rel->pose.position += arm;
	rel->linear_velocity += swing;
}

//! Return our best guess of the relation at time @p when_ns using all the data the tracker has.
static void
predict_pose(TrackerSlam &t, timepoint_ns when_ns, struct xrt_space_relation *out_relation)
{
	XRT_TRACE_MARKER();

	bool valid_pred_type = t.pred_type >= SLAM_PRED_NONE && t.pred_type < SLAM_PRED_COUNT;
	SLAM_DASSERT(valid_pred_type, "Invalid prediction type (%d)", t.pred_type);

	// Get last relation computed purely from SLAM data
	xrt_space_relation rel{};
	int64_t rel_ts;
	bool empty = !t.slam_rels.get_latest(&rel_ts, &rel);

	// Stop if there is no previous relation to use for prediction
	if (empty) {
		out_relation->relation_flags = XRT_SPACE_RELATION_BITMASK_NONE;
		return;
	}

	// Use only last SLAM pose without prediction if PREDICTION_NONE
	if (t.pred_type == SLAM_PRED_NONE) {
		*out_relation = rel;
		return;
	}

	// Use only SLAM data if asking for an old point in time or PREDICTION_SP_SO_SA_SL
	SLAM_DASSERT_(rel_ts < INT64_MAX);
	if (t.pred_type == SLAM_PRED_POSE_ONLY || when_ns <= (int64_t)rel_ts) {
		t.slam_rels.get(when_ns, out_relation);
		return;
	}


	if (t.pred_type == SLAM_PRED_DEAD_RECKONING) {
		os_mutex_lock(&t.lock_ff);

		const xrt_vec3 gyro_bias = t.head_filter.gyro_bias();
		const xrt_vec3 accel_bias = t.head_filter.accel_bias();
		t_apply_dead_reckoning_with_bias( //
		    t.gyro_ff,                    //
		    t.accel_ff,                   //
		    &t.gravity_correction,        //
		    &gyro_bias,                   //
		    &accel_bias,                  //
		    when_ns,                      //
		    &rel,                         //
		    (int64_t)rel_ts,              //
		    out_relation);                //

		os_mutex_unlock(&t.lock_ff);
		t_pose_blend_apply(&t.blend, when_ns, out_relation);
		return;
	}

	os_mutex_lock(&t.lock_ff);

	// Update angular velocity with gyro data
	if (t.pred_type >= SLAM_PRED_GYRO) {
		xrt_vec3 avg_gyro{};
		m_ff_vec3_f32_filter(t.gyro_ff, rel_ts, when_ns, &avg_gyro);
		math_quat_rotate_derivative(&rel.pose.orientation, &avg_gyro, &rel.angular_velocity);
	}

	// Update linear velocity with accel data
	if (t.pred_type >= SLAM_PRED_ACCEL_GYRO) {
		xrt_vec3 avg_accel{};
		m_ff_vec3_f32_filter(t.accel_ff, rel_ts, when_ns, &avg_accel);
		xrt_vec3 world_accel{};
		math_quat_rotate_vec3(&rel.pose.orientation, &avg_accel, &world_accel);
		world_accel += t.gravity_correction;
		double slam_to_imu_dt = time_ns_to_s(t.last_imu_ts - rel_ts);
		rel.linear_velocity += world_accel * slam_to_imu_dt;
	}

	os_mutex_unlock(&t.lock_ff);

	// Do the prediction based on the updated relation
	double slam_to_now_dt = time_ns_to_s(when_ns - rel_ts);
	xrt_space_relation predicted_relation{};
	m_predict_relation(&rel, slam_to_now_dt, &predicted_relation);

	*out_relation = predicted_relation;
}

//! Various filters to remove noise from the predicted trajectory.
static void
filter_pose(TrackerSlam &t, timepoint_ns when_ns, struct xrt_space_relation *out_relation)
{
	XRT_TRACE_MARKER();

	if (t.filter.use_moving_average_filter) {
		if (out_relation->relation_flags & XRT_SPACE_RELATION_POSITION_VALID_BIT) {
			xrt_vec3 pos = out_relation->pose.position;
			m_ff_vec3_f32_push(t.filter.pos_ff, &pos, when_ns);
		}

		if (out_relation->relation_flags & XRT_SPACE_RELATION_ORIENTATION_VALID_BIT) {
			// Don't save w component as we can retrieve it knowing these are (almost) unit quaternions
			xrt_vec3 rot = {out_relation->pose.orientation.x, out_relation->pose.orientation.y,
			                out_relation->pose.orientation.z};
			m_ff_vec3_f32_push(t.filter.rot_ff, &rot, when_ns);
		}

		// Get averages in time window
		timepoint_ns window = t.filter.window * U_TIME_1MS_IN_NS;
		xrt_vec3 avg_pos;
		m_ff_vec3_f32_filter(t.filter.pos_ff, when_ns - window, when_ns, &avg_pos);
		xrt_vec3 avg_rot; // Naive but good enough rotation average
		m_ff_vec3_f32_filter(t.filter.rot_ff, when_ns - window, when_ns, &avg_rot);

		// Considering the naive averaging this W is a bit wrong, but it feels reasonably well
		float avg_rot_w = sqrtf(1 - (avg_rot.x * avg_rot.x + avg_rot.y * avg_rot.y + avg_rot.z * avg_rot.z));
		out_relation->pose.orientation = xrt_quat{avg_rot.x, avg_rot.y, avg_rot.z, avg_rot_w};
		out_relation->pose.position = avg_pos;

		//! @todo Implement the quaternion averaging with a m_ff_vec4_f32 and
		//! normalization. Although it would be best to have a way of generalizing
		//! types before so as to not have redundant copies of ff logic.
	}

	if (t.filter.use_exponential_smoothing_filter) {
		xrt_space_relation &last = t.filter.last;
		xrt_space_relation &target = t.filter.target;
		target = *out_relation;
		m_space_relation_interpolate(&last, &target, t.filter.alpha, target.relation_flags, &last);
		*out_relation = last;
	}

	if (t.filter.use_one_euro_filter) {
		xrt_pose &p = out_relation->pose;
		if (out_relation->relation_flags & XRT_SPACE_RELATION_POSITION_VALID_BIT) {
			m_filter_euro_vec3_run(&t.filter.pos_oe, when_ns, &p.position, &p.position);
		}
		if (out_relation->relation_flags & XRT_SPACE_RELATION_ORIENTATION_VALID_BIT) {
			m_filter_euro_quat_run(&t.filter.rot_oe, when_ns, &p.orientation, &p.orientation);
		}
	}
}

static void
setup_ui(TrackerSlam &t)
{
	t.pred_combo.count = SLAM_PRED_COUNT;
	t.pred_combo.options = "NONE\0POSE_ONLY\0GYRO\0ACCEL_GYRO\0DEAD_RECKONING\0";
	t.pred_combo.value = (int *)&t.pred_type;
	t.ui_sink = vector<u_sink_debug>(t.cam_count);
	for (size_t i = 0; i < t.ui_sink.size(); i++) {
		u_sink_debug_init(&t.ui_sink[i]);
	}
	os_mutex_init(&t.lock_ff);
	m_ff_vec3_f32_alloc(&t.gyro_ff, 1000);
	m_ff_vec3_f32_alloc(&t.accel_ff, 1000);
	m_ff_vec3_f32_alloc(&t.filter.pos_ff, 1000);
	m_ff_vec3_f32_alloc(&t.filter.rot_ff, 1000);

	u_var_add_root(&t, "SLAM Tracker", true);
	u_var_add_log_level(&t, &t.log_level, "Log Level");
	u_var_add_bool(&t, &t.submit, "Submit data to SLAM");

	u_var_button_cb reset_state_cb = [](void *t_ptr) {
		TrackerSlam &t = *(TrackerSlam *)t_ptr;

		std::unique_lock backend_lock(t.backend_mutex);
		std::lock_guard lock(t.state_mutex);
		if (t.started && t.vit.tracker_reset(t.tracker) != VIT_SUCCESS) {
			SLAM_WARN("Failed to reset VIT tracker");
		}
	};
	t.reset_state_btn.cb = reset_state_cb;
	t.reset_state_btn.ptr = &t;
	u_var_add_button(&t, &t.reset_state_btn, "Reset tracker state");

	u_var_add_bool(&t, &t.gt.override_tracking, "Track with ground truth (if available)");
	euroc_recorder_add_ui(t.euroc_recorder, &t, "");

	u_var_add_gui_header(&t, NULL, "Trajectory Filter");
	u_var_add_bool(&t, &t.filter.use_moving_average_filter, "Enable moving average filter");
	u_var_add_f64(&t, &t.filter.window, "Window size (ms)");
	u_var_add_bool(&t, &t.filter.use_exponential_smoothing_filter, "Enable exponential smoothing filter");
	u_var_add_f32(&t, &t.filter.alpha, "Smoothing factor");
	u_var_add_bool(&t, &t.filter.use_one_euro_filter, "Enable one euro filter");
	u_var_add_f32(&t, &t.filter.pos_oe.base.fc_min, "Position minimum cutoff");
	u_var_add_f32(&t, &t.filter.pos_oe.base.beta, "Position beta speed");
	u_var_add_f32(&t, &t.filter.pos_oe.base.fc_min_d, "Position minimum delta cutoff");
	u_var_add_f32(&t, &t.filter.rot_oe.base.fc_min, "Orientation minimum cutoff");
	u_var_add_f32(&t, &t.filter.rot_oe.base.beta, "Orientation beta speed");
	u_var_add_f32(&t, &t.filter.rot_oe.base.fc_min_d, "Orientation minimum delta cutoff");

	u_var_add_gui_header(&t, NULL, "Prediction");
	u_var_add_combo(&t, &t.pred_combo, "Prediction Type");
	u_var_add_i32(&t, &t.dbg_pred_every, "Debug prediction skips (try 30)");
	u_var_add_ro_ff_vec3_f32(&t, t.gyro_ff, "Gyroscope");
	u_var_add_ro_ff_vec3_f32(&t, t.accel_ff, "Accelerometer");
	u_var_add_f32(&t, &t.gravity_correction.z, "Gravity Correction");
	for (size_t i = 0; i < t.ui_sink.size(); i++) {
		char label[64] = {0};
		snprintf(label, sizeof(label), "Camera %zu", i);
		u_var_add_sink_debug(&t, &t.ui_sink[i], label);
	}

	u_var_add_gui_header(&t, NULL, "Stats");
	u_var_add_ro_raw_text(&t, "\nRecord to CSV files", "Record to CSV files");
	u_var_add_bool(&t, &t.slam_traj_writer->enabled, "Record tracked trajectory");
	u_var_add_bool(&t, &t.pred_traj_writer->enabled, "Record predicted trajectory");
	u_var_add_bool(&t, &t.filt_traj_writer->enabled, "Record filtered trajectory");
	u_var_add_bool(&t, &t.slam_times_writer->enabled, "Record tracker times");
	u_var_add_bool(&t, &t.slam_features_writer->enabled, "Record feature count");
	timing_ui_setup(t);
	features_ui_setup(t);
	// Later, gt_ui_setup will setup the tracking error UI if ground truth becomes available
}

//! The calibration with the place of the motion sensor that is in use, see @ref t_slam_set_sensor_offset.
static t_slam_calibration
calibration_in_use(const TrackerSlam &t)
{
	t_slam_calibration c = t.calibration;
	for (int i = 0; i < c.cam_count; i++) {
		// Column major, the last column is where the camera is.
		float *v = c.cams[i].T_imu_cam.v;
		v[12] += t.sensor_offset.x;
		v[13] += t.sensor_offset.y;
		v[14] += t.sensor_offset.z;
	}
	return c;
}

static void
add_camera_calibration(const TrackerSlam &t, const t_slam_camera_calibration *calib, uint32_t cam_index)
{
	const t_camera_calibration &view = calib->base;

	vit_camera_calibration params = {};
	params.camera_index = cam_index;
	params.width = view.image_size_pixels.w;
	params.height = view.image_size_pixels.h;
	params.frequency = calib->frequency;

	params.fx = view.intrinsics[0][0];
	params.fy = view.intrinsics[1][1];
	params.cx = view.intrinsics[0][2];
	params.cy = view.intrinsics[1][2];

	switch (view.distortion_model) {
	case T_DISTORTION_OPENCV_RADTAN_8: {
		params.model = VIT_CAMERA_DISTORTION_RT8;
		const size_t size = sizeof(struct t_camera_calibration_rt8_params) + sizeof(double);
		params.distortion_count = size / sizeof(double);
		SLAM_ASSERT_(params.distortion_count == 9);

		memcpy(params.distortion, &view.rt8, size);

		// -1 metric radius tells Basalt to estimate the metric radius on its own.
		params.distortion[8] = -1.f;
		break;
	}
	case T_DISTORTION_WMR: {
		params.model = VIT_CAMERA_DISTORTION_RT8;
		const size_t size = sizeof(struct t_camera_calibration_rt8_params) + sizeof(double);
		params.distortion_count = size / sizeof(double);
		SLAM_ASSERT_(params.distortion_count == 9);

		memcpy(params.distortion, &view.wmr, size);

		params.distortion[8] = view.wmr.rpmax;

		break;
	}
	case T_DISTORTION_FISHEYE_KB4: {
		params.model = VIT_CAMERA_DISTORTION_KB4;
		const size_t size = sizeof(struct t_camera_calibration_kb4_params);
		params.distortion_count = size / sizeof(double);
		SLAM_ASSERT_(params.distortion_count == 4);

		memcpy(params.distortion, &view.kb4, size);
		break;
	}
	default:
		SLAM_ASSERT(false, "SLAM doesn't support distortion type %s",
		            t_stringify_camera_distortion_model(view.distortion_model));
		break;
	}

	if (calib->has_fisheye62 && u_tune_on(U_TUNE_EXACT_LENS)) {
		params.model = VIT_CAMERA_DISTORTION_FISHEYE62;
		params.distortion_count = ARRAY_SIZE(calib->fisheye62);
		memcpy(params.distortion, calib->fisheye62, sizeof(calib->fisheye62));
	}
	if (cam_index == 0) {
		U_LOG_I("Head tracking uses %s", params.model == VIT_CAMERA_DISTORTION_FISHEYE62
		                                     ? "the exact lenses"
		                                     : "simplified lenses");
	}

	xrt_matrix_4x4 T; // Row major T_imu_cam
	math_matrix_4x4_transpose(&calib->T_imu_cam, &T);

	// Converts the xrt_matrix_4x4 from float to double
	for (size_t i = 0; i < ARRAY_SIZE(params.transform); ++i)
		params.transform[i] = T.v[i];

	SLAM_DEBUG("DIAG VIT cam%u %ux%u fx=%f fy=%f cx=%f cy=%f hz=%f", cam_index, params.width,
	           params.height, params.fx, params.fy, params.cx, params.cy, params.frequency);
	for (size_t i = 0; i < 16; i++) SLAM_DEBUG("DIAG VIT cam%u T[%zu]=%.9g", cam_index, i, params.transform[i]);
	for (size_t i = 0; i < params.distortion_count; i++) SLAM_DEBUG("DIAG VIT cam%u d[%zu]=%.9g", cam_index, i, params.distortion[i]);
	vit_result_t vres = t.vit.tracker_add_camera_calibration(t.tracker, &params);
	if (vres != VIT_SUCCESS) {
		SLAM_ERROR("Failed to add camera calibration for camera %u", cam_index);
	}
}

static void
add_imu_calibration(const TrackerSlam &t, const t_slam_imu_calibration *imu_calib)
{
	vit_imu_calibration_t params = {};
	params.imu_index = 0;
	params.frequency = imu_calib->frequency;

	// TODO improve memcpy size calculation

	const t_inertial_calibration &accel = imu_calib->base.accel;
	memcpy(params.accel.transform, accel.transform, sizeof(double) * 9);
	memcpy(params.accel.offset, accel.offset, sizeof(double) * 3);
	memcpy(params.accel.bias_std, accel.bias_std, sizeof(double) * 3);
	memcpy(params.accel.noise_std, accel.noise_std, sizeof(double) * 3);

	const t_inertial_calibration &gyro = imu_calib->base.gyro;
	memcpy(params.gyro.transform, gyro.transform, sizeof(double) * 9);
	memcpy(params.gyro.offset, gyro.offset, sizeof(double) * 3);
	memcpy(params.gyro.bias_std, gyro.bias_std, sizeof(double) * 3);
	memcpy(params.gyro.noise_std, gyro.noise_std, sizeof(double) * 3);

	vit_result_t vres = t.vit.tracker_add_imu_calibration(t.tracker, &params);
	if (vres != VIT_SUCCESS) {
		SLAM_ERROR("Failed to add imu calibration");
	}
}

static void
send_calibration(const TrackerSlam &t, const t_slam_calibration &c)
{
	// Try to send camera calibration data to the SLAM system
	if (t.exts.has_add_camera_calibration) {
		for (int i = 0; i < c.cam_count; i++) {
			SLAM_INFO("Sending Camera %d calibration from Monado", i);
			add_camera_calibration(t, &c.cams[i], i);
		}
	} else {
		SLAM_WARN("Tracker doesn't support camera calibration");
	}

	// Try to send IMU calibration data to the SLAM system
	if (t.exts.has_add_imu_calibration) {
		SLAM_INFO("Sending IMU calibration from Monado");
		add_imu_calibration(t, &c.imu);
	} else {
		SLAM_WARN("Tracker doesn't support IMU calibration");
	}
}

} // namespace xrt::auxiliary::tracking::slam

using namespace xrt::auxiliary::tracking::slam;

/*
 *
 * External functions
 *
 */

extern "C" void
t_slam_set_sensor_offset(struct xrt_tracked_slam *xts, const struct xrt_vec3 *sensor_offset)
{
	auto &t = *container_of(xts, TrackerSlam, base);
	std::lock_guard lock(t.state_mutex);
	t.next_sensor_offset = *sensor_offset;
}

extern "C" int
t_slam_restart(struct xrt_tracked_slam *xts)
{
	auto &t = *container_of(xts, TrackerSlam, base);
	if (!t.backend_recreate) {
		SLAM_WARN("SLAM_BACKEND_RECREATE is disabled; enable only with a restart-compatible backend");
		return -1;
	}
	std::unique_lock backend_lock(t.backend_mutex);
	std::lock_guard lock(t.state_mutex);
	if (t.started && t.vit.tracker_stop(t.tracker) != VIT_SUCCESS) {
		SLAM_ERROR("Failed to stop VIT session for restart");
		return -1;
	}
	t.started = false;
	if (t.tracker != nullptr) {
		t.vit.tracker_destroy(t.tracker);
		t.tracker = nullptr;
	}

	/* VIT reset is asynchronous in Basalt and leaves its input queues and
	 * optical flow alive. Recreate the backend so no pre-gap state can escape. */
	t.slam_rels.clear();
	t_pose_blend_reset(&t.blend);
	t.head_filter.reset();
	t.last_rel = XRT_SPACE_RELATION_ZERO;
	t.last_ts = 0;
	t.last_imu_ts = INT64_MIN;
	std::fill(t.last_cam_ts.begin(), t.last_cam_ts.end(), INT64_MIN);
	t.dbg_pred_counter = 0;
	t.features.last.total = -1;
	t.numbers = {};
	t.moving_pictures.clear();
	if (t.recorder) {
		t.recorder->started_over();
	}
	if (auto recording = t.current_recording()) {
		recording->started_over();
	}
	{
		unique_lock lock(t.last_hand_masks_mutex);
		t.last_hand_masks = {};
	}
	{
		unique_lock lock(t.last_controller_masks_mutex);
		t.last_controller_masks = {};
	}
	os_mutex_lock(&t.lock_ff);
	m_ff_vec3_f32_free(&t.gyro_ff);
	m_ff_vec3_f32_free(&t.accel_ff);
	m_ff_vec3_f32_alloc(&t.gyro_ff, 1000);
	m_ff_vec3_f32_alloc(&t.accel_ff, 1000);
	os_mutex_unlock(&t.lock_ff);
	m_ff_vec3_f32_free(&t.filter.pos_ff);
	m_ff_vec3_f32_free(&t.filter.rot_ff);
	m_ff_vec3_f32_alloc(&t.filter.pos_ff, 1000);
	m_ff_vec3_f32_alloc(&t.filter.rot_ff, 1000);
	t.filter.last = XRT_SPACE_RELATION_ZERO;
	t.filter.target = XRT_SPACE_RELATION_ZERO;
	m_filter_euro_vec3_init(&t.filter.pos_oe, t.filter.min_cutoff, t.filter.min_dcutoff, t.filter.beta);
	m_filter_euro_quat_init(&t.filter.rot_oe, t.filter.min_cutoff, t.filter.min_dcutoff, t.filter.beta);

	if (t.vit.tracker_create(&t.system_config, &t.tracker) != VIT_SUCCESS) {
		SLAM_ERROR("Failed to recreate VIT tracker");
		return -1;
	}
	if (t.use_driver_calibration) {
		t.sensor_offset = t.next_sensor_offset;
		send_calibration(t, calibration_in_use(t));
		t.moving_pictures.calibration(calibration_in_use(t), u_tune_on(U_TUNE_EXACT_LENS));
	}
	if (t.timing.enabled) {
		t.vit.tracker_enable_extension(t.tracker, VIT_TRACKER_EXTENSION_POSE_TIMING, true);
	}
	if (t.features.enabled) {
		t.vit.tracker_enable_extension(t.tracker, VIT_TRACKER_EXTENSION_POSE_FEATURES, true);
	}
	if (t.vit.tracker_start(t.tracker) != VIT_SUCCESS) {
		SLAM_ERROR("Failed to start replacement VIT tracker");
		return -1;
	}
	t.started = true;
	SLAM_INFO("VIT session restarted; cleared input queues and prediction history");
	return 0;
}

extern "C" int
t_slam_reset(struct xrt_tracked_slam *xts)
{
	auto &t = *container_of(xts, TrackerSlam, base);
	std::unique_lock backend_lock(t.backend_mutex);
	std::lock_guard lock(t.state_mutex);
	if (!t.started || t.vit.tracker_reset(t.tracker) != VIT_SUCCESS) {
		SLAM_WARN("Failed to reset VIT tracker");
		return -1;
	}

	// Forget the poses of the previous map so prediction and filters start from the new one.
	t.slam_rels.clear();
	t_pose_blend_reset(&t.blend);
	t.head_filter.reset();
	t.last_rel = XRT_SPACE_RELATION_ZERO;
	t.last_ts = 0;
	t.filter.last = XRT_SPACE_RELATION_ZERO;
	t.filter.target = XRT_SPACE_RELATION_ZERO;
	m_filter_euro_vec3_init(&t.filter.pos_oe, t.filter.min_cutoff, t.filter.min_dcutoff, t.filter.beta);
	m_filter_euro_quat_init(&t.filter.rot_oe, t.filter.min_cutoff, t.filter.min_dcutoff, t.filter.beta);
	t.features.last.total = -1;
	t.numbers = {};
	t.moving_pictures.clear();
	if (t.recorder) {
		t.recorder->started_over();
	}
	if (auto recording = t.current_recording()) {
		recording->started_over();
	}

	SLAM_INFO("VIT tracker reset; cleared prediction history");
	return 0;
}

extern "C" bool
t_slam_recording_start(struct xrt_tracked_slam *xts, const char *path, uint64_t max_bytes)
{
	auto &t = *container_of(xts, TrackerSlam, base);
	t_slam_recording_stop(xts);
	// Five seconds of five cameras, for a disk that is busy. Only taken when it is needed.
	std::shared_ptr<SlamRecorder> r = SlamRecorder::open(path, max_bytes, 256 * 1024 * 1024);
	if (!r) {
		return false;
	}
	{
		std::lock_guard lock(t.state_mutex);
		r->calibration(calibration_in_use(t));
	}
	std::lock_guard lock(t.recording_mutex);
	t.recording = r;
	return true;
}

extern "C" void
t_slam_recording_stop(struct xrt_tracked_slam *xts)
{
	auto &t = *container_of(xts, TrackerSlam, base);
	std::shared_ptr<SlamRecorder> r;
	{
		std::lock_guard lock(t.recording_mutex);
		r.swap(t.recording);
	}
	if (r) {
		if (t.recording_closing.joinable()) {
			t.recording_closing.join();
		}
		t.recording_closing = std::thread([r] { r->close(); });
	}
}

extern "C" bool
t_slam_recording_get(struct xrt_tracked_slam *xts, struct t_slam_recording *out)
{
	auto &t = *container_of(xts, TrackerSlam, base);
	auto r = t.current_recording();
	if (!r) {
		return false;
	}
	const SlamRecorder::Totals totals = r->totals();
	*out = {totals.bytes, totals.pictures, totals.lost_pictures, totals.ended};
	return true;
}

extern "C" void
t_slam_recording_add(struct xrt_tracked_slam *xts, char type, const void *contents, size_t size)
{
	auto &t = *container_of(xts, TrackerSlam, base);
	if (auto r = t.current_recording()) {
		r->extra(type, contents, size);
	}
}

extern "C" bool
t_slam_get_features(struct xrt_tracked_slam *xts, struct t_slam_features *out)
{
	auto &t = *container_of(xts, TrackerSlam, base);
	std::unique_lock lock(t.state_mutex, std::try_to_lock);
	if (!lock.owns_lock() || t.features.last.total < 0) {
		return false;
	}
	*out = t.features.last;
	return true;
}

extern "C" float
t_slam_get_corrections_per_minute(struct xrt_tracked_slam *xts)
{
	auto &t = *container_of(xts, TrackerSlam, base);
	return t.corrections_per_minute;
}

extern "C" enum m_relation_history_result
t_slam_get_sample_at(struct xrt_tracked_slam *xts,
                     timepoint_ns when_ns,
                     timepoint_ns *out_latest_ts,
                     struct xrt_space_relation *out_relation)
{
    auto &t = *container_of(xts, TrackerSlam, base);
    *out_latest_ts = 0;
    *out_relation = XRT_SPACE_RELATION_ZERO;
    std::shared_lock backend_lock(t.backend_mutex, std::try_to_lock);
    if (!backend_lock.owns_lock()) return M_RELATION_HISTORY_RESULT_INVALID;
    std::lock_guard lock(t.state_mutex);
    if (!t.started) return M_RELATION_HISTORY_RESULT_INVALID;
    flush_poses(t);
    xrt_space_relation latest{};
    if (!t.slam_rels.get_latest(out_latest_ts, &latest)) return M_RELATION_HISTORY_RESULT_INVALID;
    auto result = t.slam_rels.get(when_ns, out_relation);
    if (result != M_RELATION_HISTORY_RESULT_EXACT && result != M_RELATION_HISTORY_RESULT_INTERPOLATED) {
        *out_relation = XRT_SPACE_RELATION_ZERO;
    }
    move_to_origin(t, out_relation);
    return result;
}

extern "C" bool
t_slam_get_latest_sample(struct xrt_tracked_slam *xts,
                         timepoint_ns when_ns,
                         timepoint_ns *out_ts,
                         struct xrt_space_relation *out_relation,
                         struct xrt_space_relation *out_query_relation)
{
	auto &t = *container_of(xts, TrackerSlam, base);
	*out_relation = XRT_SPACE_RELATION_ZERO;
	*out_query_relation = XRT_SPACE_RELATION_ZERO;
	std::shared_lock backend_lock(t.backend_mutex, std::try_to_lock);
	if (!backend_lock.owns_lock()) {
		return false;
	}
	std::lock_guard lock(t.state_mutex);
	if (!t.started) {
		return false;
	}
	flush_poses(t);
	// Keep the configured IMU prediction for display poses. The guard consumes only
	// the source sample below, so historical camera queries cannot change its cadence.
	predict_pose(t, when_ns, out_query_relation);
	move_to_origin(t, out_query_relation);
	bool found = t.slam_rels.get_latest(out_ts, out_relation);
	move_to_origin(t, out_relation);
	return found;
}

//! Get a filtered prediction from the SLAM tracked poses.
extern "C" void
t_slam_get_tracked_pose(struct xrt_tracked_slam *xts, timepoint_ns when_ns, struct xrt_space_relation *out_relation)
{
	XRT_TRACE_MARKER();

	auto &t = *container_of(xts, TrackerSlam, base);

	*out_relation = XRT_SPACE_RELATION_ZERO;
	// Report no pose rather than stall the caller while the backend is being replaced.
	std::shared_lock backend_lock(t.backend_mutex, std::try_to_lock);
	if (!backend_lock.owns_lock()) {
		return;
	}
	std::lock_guard lock(t.state_mutex);
	if (!t.started) {
		return;
	}

	//! @todo This should not be cached, the same timestamp can be requested at a
	//! later time on the frame for a better prediction.
	if (when_ns == t.last_ts) {
		*out_relation = t.last_rel;
		return;
	}

	flush_poses(t);

	predict_pose(t, when_ns, out_relation);
	move_to_origin(t, out_relation);
	t.pred_traj_writer->push({when_ns, out_relation->pose});

	filter_pose(t, when_ns, out_relation);
	t.filt_traj_writer->push({when_ns, out_relation->pose});

	t.last_rel = *out_relation;
	t.last_ts = when_ns;

	if (t.gt.override_tracking) {
		out_relation->pose = gt2xr_pose(t.gt.origin, get_gt_pose_at(*t.gt.trajectory, when_ns));
	}
}

//! Receive and register ground truth to use for trajectory error metrics.
extern "C" void
t_slam_gt_sink_push(struct xrt_pose_sink *sink, xrt_pose_sample *sample)
{
	XRT_TRACE_MARKER();

	auto &t = *container_of(sink, TrackerSlam, gt_sink);

	if (t.gt.trajectory->empty()) {
		t.gt.origin = sample->pose;
		gt_ui_setup(t);
	}

	t.gt.trajectory->insert_or_assign(sample->timestamp_ns, sample->pose);
	xrt_sink_push_pose(t.euroc_recorder->gt, sample);
}

//! Receive and register masks to use in the next image
extern "C" void
t_slam_hand_mask_sink_push(struct xrt_device_masks_sink *sink, struct xrt_device_masks_sample *hand_masks)
{
	XRT_TRACE_MARKER();

	auto &t = *container_of(sink, TrackerSlam, hand_masks_sink);
	unique_lock lock(t.last_hand_masks_mutex);
	t.last_hand_masks = *hand_masks;
}

//! Receive and register masks to use in the next image
extern "C" void
t_slam_controller_mask_sink_push(struct xrt_device_masks_sink *sink, struct xrt_device_masks_sample *controller_masks)
{
	XRT_TRACE_MARKER();

	auto &t = *container_of(sink, TrackerSlam, controller_masks_sink);
	unique_lock lock(t.last_controller_masks_mutex);
	t.last_controller_masks = *controller_masks;
}

//! Receive and send IMU samples to the external SLAM system
extern "C" void
t_slam_receive_imu(struct xrt_imu_sink *sink, struct xrt_imu_sample *s)
{
	XRT_TRACE_MARKER();

	auto &t = *container_of(sink, TrackerSlam, imu_sink);

	std::shared_lock backend_lock(t.backend_mutex, std::try_to_lock);
	if (!backend_lock.owns_lock() || !t.started) {
		return;
	}

	timepoint_ns ts = s->timestamp_ns;
	xrt_vec3_f64 a = s->accel_m_s2;
	xrt_vec3_f64 w = s->gyro_rad_secs;

	timepoint_ns now = (timepoint_ns)os_monotonic_get_ns();
	SLAM_TRACE("[%ld] imu t=%ld  a=[%f,%f,%f] w=[%f,%f,%f]", now, ts, a.x, a.y, a.z, w.x, w.y, w.z);
	{
		std::lock_guard lock(t.state_mutex);
		// Check monotonically increasing timestamps.
		if (ts <= t.last_imu_ts) {
			SLAM_WARN("Sample (%" PRId64 ") is older than last (%" PRId64 ") by %" PRId64 " ns", ts,
			          t.last_imu_ts, t.last_imu_ts - ts);
			return;
		}
		t.last_imu_ts = ts;
		struct xrt_vec3 gyro = {(float)w.x, (float)w.y, (float)w.z};
		struct xrt_vec3 accel = {(float)a.x, (float)a.y, (float)a.z};
		os_mutex_lock(&t.lock_ff);
		m_ff_vec3_f32_push(t.gyro_ff, &gyro, ts);
		m_ff_vec3_f32_push(t.accel_ff, &accel, ts);
		os_mutex_unlock(&t.lock_ff);
		if (t.recorder) {
			t.recorder->imu(ts, accel, gyro);
		}
		if (auto recording = t.current_recording()) {
			recording->imu(ts, accel, gyro);
		}
	}

	//! @todo There are many conversions like these between xrt and
	//! slam_tracker.hpp types. Implement a casting mechanism to avoid copies.
	vit_imu_sample_t sample = {};
	sample.timestamp = ts;
	sample.ax = a.x;
	sample.ay = a.y;
	sample.az = a.z;
	sample.wx = w.x;
	sample.wy = w.y;
	sample.wz = w.z;

	if (t.submit) {
		t.vit.tracker_push_imu_sample(t.tracker, &sample);
	}

	xrt_sink_push_imu(t.euroc_recorder->imu, s);
}

//! Push the frame to the external SLAM system
static void
receive_frame(TrackerSlam &t, struct xrt_frame *frame, uint32_t cam_index)
{
	XRT_TRACE_MARKER();

	std::shared_lock backend_lock(t.backend_mutex);
	if (!t.started) {
		return;
	}

	SLAM_DASSERT_(frame->timestamp < INT64_MAX);

	// Return early if we don't submit
	if (!t.submit) {
		return;
	}

	timepoint_ns ts = (int64_t)frame->timestamp;
	{
		std::lock_guard lock(t.state_mutex);
		if (cam_index == t.cam_count - 1) {
			flush_poses(t); // Flush even when no app requests poses.
		}
		SLAM_DASSERT(t.last_cam_ts[0] != INT64_MIN || cam_index == 0, "First frame was not a cam0 frame");
		timepoint_ns &last_ts = t.last_cam_ts[cam_index];
		SLAM_TRACE("[%" PRId64 "] cam%d frame t=%" PRId64, os_monotonic_get_ns(), cam_index, ts);
		if (last_ts >= ts) {
			SLAM_WARN("Frame (%" PRId64 ") is older than last (%" PRId64 ") by %" PRId64 " ns", ts, last_ts,
			          last_ts - ts);
		}
		last_ts = ts;
	}

	// Construct and send the image sample
	vit_img_sample sample = {};
	sample.cam_index = cam_index;
	sample.timestamp = ts;

	sample.data = frame->data;
	sample.width = frame->width;
	sample.height = frame->height;
	sample.stride = frame->stride;
	sample.size = frame->size;

	// TODO check format before
	switch (frame->format) {
	case XRT_FORMAT_L8: sample.format = VIT_IMAGE_FORMAT_L8; break;
	case XRT_FORMAT_R8G8B8: sample.format = VIT_IMAGE_FORMAT_R8G8B8; break;
	default: SLAM_ERROR("Unknown image format"); return;
	}

	xrt_device_masks_sample mask_samples[2];
	{
		unique_lock hand_masks_lock(t.last_hand_masks_mutex);
		mask_samples[0] = t.last_hand_masks;

		unique_lock controller_masks_lock(t.last_controller_masks_mutex);
		mask_samples[1] = t.last_controller_masks;
	}

	std::vector<vit_mask_t> masks;
	std::vector<SlamRecorder::Mask> recorded_masks;
	const auto recording = t.current_recording();

	for (auto &mask_sample : mask_samples) {
		auto &device_view = mask_sample.views[cam_index];
		for (auto &hand : device_view.devices) {
			if (recording && (hand.enabled || hand.known)) {
				const uint8_t flags = (hand.enabled ? 1 : 0) | (hand.forearm ? 2 : 0);
				recorded_masks.push_back({hand.rect.x, hand.rect.y, hand.rect.w, hand.rect.h, flags});
			}
			if (!hand.enabled) {
				continue;
			}

			vit_mask_t mask{};
			mask.x = hand.rect.x;
			mask.y = hand.rect.y;
			mask.w = hand.rect.w;
			mask.h = hand.rect.h;
			masks.push_back(mask);
		}
	}

	if (cam_index < 2) {
		t.front_pictures.total++;
		t.front_pictures.controllers += !masks.empty();
		t.front_pictures.forearms += mask_samples[1].views[cam_index].forearms;
	}

	if (u_tune_on(U_TUNE_IGNORE_SCREENS)) {
		if (auto r = t.moving_pictures.mask(ts, cam_index)) {
			masks.push_back({r->x, r->y, r->w, r->h});
			if (recording) {
				recorded_masks.push_back({r->x, r->y, r->w, r->h, 1});
			}
		}
	}

	sample.mask_count = masks.size();
	sample.masks = masks.empty() ? nullptr : masks.data();

	if (recording && frame->format == XRT_FORMAT_L8) {
		recording->frame(ts, cam_index, frame->data, frame->stride, frame->width, frame->height, recorded_masks,
		                 t.cam_count);
	}

	{
		XRT_TRACE_IDENT(slam_push);
		t.vit.tracker_push_img_sample(t.tracker, &sample);
	}
}

#define DEFINE_RECEIVE_CAM(cam_id)                                                                                     \
	extern "C" void t_slam_receive_cam##cam_id(struct xrt_frame_sink *sink, struct xrt_frame *frame)               \
	{                                                                                                              \
		auto &t = *container_of(sink, TrackerSlam, cam_sinks[cam_id]);                                         \
		receive_frame(t, frame, cam_id);                                                                       \
		u_sink_debug_push_frame(&t.ui_sink[cam_id], frame);                                                    \
		xrt_sink_push_frame(t.euroc_recorder->cams[cam_id], frame);                                            \
	}

DEFINE_RECEIVE_CAM(0)
DEFINE_RECEIVE_CAM(1)
DEFINE_RECEIVE_CAM(2)
DEFINE_RECEIVE_CAM(3)
DEFINE_RECEIVE_CAM(4)

//! Define a function for each XRT_TRACKING_MAX_SLAM_CAMS and reference it in this array
void (*t_slam_receive_cam[XRT_TRACKING_MAX_SLAM_CAMS])(xrt_frame_sink *, xrt_frame *) = {
    t_slam_receive_cam0, //
    t_slam_receive_cam1, //
    t_slam_receive_cam2, //
    t_slam_receive_cam3, //
    t_slam_receive_cam4, //
};


extern "C" void
t_slam_node_break_apart(struct xrt_frame_node *node)
{
	auto &t = *container_of(node, TrackerSlam, node);
	if (t.ovr_tracker != NULL) {
		t_openvr_tracker_stop(t.ovr_tracker);
	}

	std::unique_lock backend_lock(t.backend_mutex);
	std::lock_guard lock(t.state_mutex);
	if (!t.started) {
		return;
	}
	vit_result_t vres = t.vit.tracker_stop(t.tracker);
	if (vres != VIT_SUCCESS) {
		SLAM_ERROR("Failed to stop VIT tracker");
		return;
	}

	t.started = false;
	SLAM_DEBUG("SLAM tracker dismantled");
}

extern "C" void
t_slam_node_destroy(struct xrt_frame_node *node)
{
	auto t_ptr = container_of(node, TrackerSlam, node);
	auto &t = *t_ptr; // Needed by SLAM_DEBUG
	SLAM_DEBUG("Destroying SLAM tracker");
	u_var_remove_root(t_ptr);

	// Stop the backend first: its threads deliver poses into the buffers and writers freed below.
	{
		std::unique_lock backend_lock(t.backend_mutex);
		std::lock_guard lock(t.state_mutex);
		if (t.tracker != nullptr) {
			t.vit.tracker_destroy(t.tracker);
			t.tracker = nullptr;
		}
		t_vit_bundle_unload(&t.vit);
	}

	t_slam_recording_stop(&t.base);
	if (t.recording_closing.joinable()) {
		t.recording_closing.join();
	}

	if (t.ovr_tracker != NULL) {
		t_openvr_tracker_destroy(t.ovr_tracker);
	}
	delete t.gt.trajectory;
	delete t.slam_times_writer;
	delete t.slam_features_writer;
	delete t.slam_traj_writer;
	delete t.pred_traj_writer;
	delete t.filt_traj_writer;
	for (size_t i = 0; i < t.ui_sink.size(); i++) {
		u_sink_debug_destroy(&t.ui_sink[i]);
	}
	m_ff_vec3_f32_free(&t.gyro_ff);
	m_ff_vec3_f32_free(&t.accel_ff);
	os_mutex_destroy(&t.lock_ff);
	m_ff_vec3_f32_free(&t.filter.pos_ff);
	m_ff_vec3_f32_free(&t.filter.rot_ff);

	delete t_ptr;
}

extern "C" int
t_slam_start(struct xrt_tracked_slam *xts)
{
	auto &t = *container_of(xts, TrackerSlam, base);
	std::unique_lock backend_lock(t.backend_mutex);
	vit_result_t vres = t.vit.tracker_start(t.tracker);
	if (vres != VIT_SUCCESS) {
		SLAM_ERROR("Failed to start VIT tracker");
		return -1;
	}

	t.started = true;
	SLAM_DEBUG("SLAM tracker started");
	return 0;
}

extern "C" void
t_slam_fill_default_config(struct t_slam_tracker_config *config)
{
	config->log_level = debug_get_log_option_slam_log();
	config->sensor_offset = XRT_VEC3_ZERO;
	config->vit_system_library_path = debug_get_option_vit_system_library_path();
	if (config->vit_system_library_path == nullptr) {
#ifdef XRT_OS_WINDOWS
		// Shipped in the same directory as the library that this code is linked into.
		static const std::string library = [] {
			HMODULE module = nullptr;
			char path[MAX_PATH] = {};
			GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
			                       GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
			                   reinterpret_cast<const char *>(&t_slam_fill_default_config), &module);
			GetModuleFileNameA(module, path, sizeof(path) - 1);
			std::string directory(path);
			return directory.substr(0, directory.find_last_of("\\/") + 1) + "basalt.dll";
		}();
		config->vit_system_library_path = library.c_str();
#else
		// Source installations may use /usr/local/lib, outside the system loader's search path.
		std::error_code error;
		config->vit_system_library_path = std::filesystem::is_regular_file(XRT_VIT_INSTALLED_LIBRARY, error)
		                                      ? XRT_VIT_INSTALLED_LIBRARY
		                                      : PREFERRED_VIT_SYSTEM_LIBRARY;
#endif
	}
	config->slam_config = debug_get_option_slam_config();
	config->slam_ui = debug_get_bool_option_slam_ui();
	config->submit_from_start = debug_get_bool_option_slam_submit_from_start();
	config->openvr_groundtruth_device = int(debug_get_num_option_slam_openvr_groundtruth_device());
	config->prediction = t_slam_prediction_type(debug_get_num_option_slam_prediction_type());
	config->write_csvs = debug_get_bool_option_slam_write_csvs();
	config->csv_path = debug_get_option_slam_csv_path();
	config->timing_stat = debug_get_bool_option_slam_timing_stat();
	config->features_stat = debug_get_bool_option_slam_features_stat();
	config->cam_count = int(debug_get_num_option_slam_cam_count());
	config->slam_calib = NULL;
}

extern "C" int
t_slam_create(struct xrt_frame_context *xfctx,
              struct t_slam_tracker_config *config,
              struct xrt_tracked_slam **out_xts,
              struct xrt_slam_sinks **out_sink)
{
	struct t_slam_tracker_config default_config = {};
	if (config == nullptr) {
		t_slam_fill_default_config(&default_config);
		config = &default_config;
	}

	enum u_logging_level log_level = config->log_level;

	std::unique_ptr<TrackerSlam> t_ptr = std::make_unique<TrackerSlam>();
	TrackerSlam &t = *t_ptr;

	t.log_level = log_level;

	SLAM_INFO("Loading VIT system library '%s'", config->vit_system_library_path);

	if (!t_vit_bundle_load(&t.vit, config->vit_system_library_path)) {
		SLAM_ERROR("Failed to load VIT system library from '%s'", config->vit_system_library_path);
		return -1;
	}

	t.backend_recreate = debug_get_option_slam_backend_recreate_override() != nullptr
	                         ? debug_get_bool_option_slam_backend_recreate()
	                         : t.vit.tracker_supports_safe_recreation && t.vit.tracker_supports_safe_recreation();
	SLAM_INFO("Backend recreation enabled=%d advertised_safe=%d", t.backend_recreate,
	          t.vit.tracker_supports_safe_recreation && t.vit.tracker_supports_safe_recreation());

	// Check the user has provided a SLAM_CONFIG file
	const char *config_file = config->slam_config;
	bool some_calib = config->slam_calib != nullptr;
	if (!config_file && !some_calib) {
		SLAM_WARN("Unable to determine sensor calibration, did you forget to set SLAM_CONFIG?");
		return -1;
	}

	struct vit_config system_config = {};
	system_config.file = config_file;
	system_config.cam_count = config->cam_count;
	system_config.show_ui = config->slam_ui;

	vit_result_t vres = t.vit.tracker_create(&system_config, &t.tracker);
	if (vres != VIT_SUCCESS) {
		SLAM_ERROR("Failed to create VIT tracker (%d)", vres);
		return -1;
	}

	vres = t.vit.tracker_get_supported_extensions(t.tracker, &t.exts);
	if (vres != VIT_SUCCESS) {
		SLAM_ERROR("Failed to get VIT tracker supported extensions (%d)", vres);
		return -1;
	}

	t.base.get_tracked_pose = t_slam_get_tracked_pose;
	t.base.restart = t_slam_restart;
	t.system_config = system_config;
	t.use_driver_calibration = !config_file;
	if (t.use_driver_calibration) {
		t.calibration = *config->slam_calib;
		t.sensor_offset = t.next_sensor_offset = config->sensor_offset;
	}

	if (!config_file) {
		SLAM_INFO("Using calibration from driver and default pipeline settings");
		send_calibration(t, calibration_in_use(t));
		t.moving_pictures.calibration(calibration_in_use(t), u_tune_on(U_TUNE_EXACT_LENS));
	} else {
		SLAM_INFO("Using sensor calibration provided by the SLAM_CONFIG file");
	}

	SLAM_ASSERT(t_slam_receive_cam[ARRAY_SIZE(t_slam_receive_cam) - 1] != nullptr, "See `cam_sink_push` docs");
	t.sinks.cam_count = config->cam_count;
	for (int i = 0; i < XRT_TRACKING_MAX_SLAM_CAMS; i++) {
		t.cam_sinks[i].push_frame = t_slam_receive_cam[i];
		t.sinks.cams[i] = &t.cam_sinks[i];
	}

	t.imu_sink.push_imu = t_slam_receive_imu;
	t.sinks.imu = &t.imu_sink;

	t.gt_sink.push_pose = t_slam_gt_sink_push;
	t.sinks.gt = &t.gt_sink;

	t.hand_masks_sink.push_device_masks = t_slam_hand_mask_sink_push;
	t.sinks.hand_masks = &t.hand_masks_sink;

	t.controller_masks_sink.push_device_masks = t_slam_controller_mask_sink_push;
	t.sinks.controller_masks = &t.controller_masks_sink;

	t.submit = config->submit_from_start;
	t.cam_count = config->cam_count;

	t.node.break_apart = t_slam_node_break_apart;
	t.node.destroy = t_slam_node_destroy;

	xrt_frame_context_add(xfctx, &t.node);

	t.euroc_recorder = euroc_recorder_create(xfctx, debug_get_option_slam_record_path(), t.cam_count,
	                                         debug_get_option_slam_record_path() != nullptr);

	t.last_imu_ts = INT64_MIN;
	t.last_cam_ts = vector<timepoint_ns>(t.cam_count, INT64_MIN);
	t.last_hand_masks = xrt_device_masks_sample{};
	t.last_controller_masks = xrt_device_masks_sample{};

	t.pred_type = config->prediction;

	m_filter_euro_vec3_init(&t.filter.pos_oe, t.filter.min_cutoff, t.filter.min_dcutoff, t.filter.beta);
	m_filter_euro_quat_init(&t.filter.rot_oe, t.filter.min_cutoff, t.filter.min_dcutoff, t.filter.beta);

	t.gt.trajectory = new Trajectory{};

	// Setup CSV files
	bool write_csvs = config->write_csvs;
	string dir = config->csv_path;
	t.slam_times_writer = new TimingWriter(dir, "timing.csv", write_csvs, t.timing.columns);
	t.slam_features_writer = new FeaturesWriter(dir, "features.csv", write_csvs, t.cam_count);
	t.slam_traj_writer = new TrajectoryWriter(dir, "tracking.csv", write_csvs);
	t.pred_traj_writer = new TrajectoryWriter(dir, "prediction.csv", write_csvs);
	t.filt_traj_writer = new TrajectoryWriter(dir, "filtering.csv", write_csvs);

	const long numbers_mb = debug_get_num_option_slam_numbers_mb();
	char root[512];
	if (numbers_mb > 0 && t.vit.pose_get_openrift_numbers != nullptr && os_file_config_home(root, sizeof(root))) {
		const string folder = string(root) + "/monado";
		os_file_make_dir(folder.c_str());
		t.recorder = SlamRecorder::open(folder + "/rift-s-head-tracking.bin", uint64_t(numbers_mb) * 1024 * 1024);
		if (t.recorder && t.use_driver_calibration) {
			t.recorder->calibration(calibration_in_use(t));
		}
	}

	setup_ui(t);
	t.slam_times_writer->set_columns(t.timing.columns);
	if (config->timing_stat && t.exts.has_pose_timing &&
	    t.vit.tracker_enable_extension(t.tracker, VIT_TRACKER_EXTENSION_POSE_TIMING, true) == VIT_SUCCESS) {
		t.timing.enabled = true;
		snprintf(t.timing.enable_btn.label, sizeof(t.timing.enable_btn.label), "%s", "[ON] Disable timing");
	}

	// Feature counts let drivers notice cameras that see nothing (headset face down or covered).
	if (config->features_stat && t.exts.has_pose_features &&
	    t.vit.tracker_enable_extension(t.tracker, VIT_TRACKER_EXTENSION_POSE_FEATURES, true) == VIT_SUCCESS) {
		t.features.enabled = true;
		snprintf(t.features.enable_btn.label, sizeof(t.features.enable_btn.label), "%s",
		         "[ON] Disable features info");
	}

	// Setup OpenVR groundtruth tracker
	if (config->openvr_groundtruth_device > 0) {
		enum openvr_device dev_class = openvr_device(config->openvr_groundtruth_device);
		const double freq = 1000.0f;
		t.ovr_tracker = t_openvr_tracker_create(freq, &dev_class, &t.sinks.gt, 1);
		if (t.ovr_tracker != NULL) {
			t_openvr_tracker_start(t.ovr_tracker);
		}
	}

	// Get ownership
	TrackerSlam *tracker = t_ptr.release();

	*out_xts = &tracker->base;
	*out_sink = &tracker->sinks;

	SLAM_DEBUG("SLAM tracker created");
	return 0;
}
