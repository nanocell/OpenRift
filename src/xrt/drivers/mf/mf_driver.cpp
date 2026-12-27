// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Media Foundation frameserver, the Windows counterpart of the V4L2 one.
 *
 * Frames are delivered unconverted: the Rift S labels its grayscale data as YUY2, any conversion would
 * destroy the metadata in it.
 *
 * @ingroup drv_mf
 */

#include "xrt/xrt_config_os.h"
#include "os/os_time.h" // windows.h without the std::byte clash

#include <mfapi.h>
#include <mferror.h>
#include <mfidl.h>
#include <mfreadwrite.h>

#include <avrt.h>

#include "mf_interface.h"

#include "util/u_debug.h"
#include "util/u_format.h"
#include "util/u_frame.h"
#include "util/u_logging.h"
#include "util/u_misc.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <cwctype>
#include <deque>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

DEBUG_GET_ONCE_LOG_OPTION(mf_log, "MF_LOG", U_LOGGING_INFO)

#define MF_DEBUG(...) U_LOG_IFL_D(debug_get_log_option_mf_log(), __VA_ARGS__)
#define MF_INFO(...) U_LOG_IFL_I(debug_get_log_option_mf_log(), __VA_ARGS__)
#define MF_WARN(...) U_LOG_IFL_W(debug_get_log_option_mf_log(), __VA_ARGS__)
#define MF_ERROR(...) U_LOG_IFL_E(debug_get_log_option_mf_log(), __VA_ARGS__)

namespace {

constexpr DWORD kStream = (DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM;

//! Requests kept in flight, so that a slow consumer does not make the camera driver drop frames.
constexpr int kRequests = 4;

//! Upper bound of samples waiting for the consumer. Old ones lose their value for tracking.
constexpr size_t kMaxQueued = 8;

//! The camera delivers 60 frames a second. This long without one means that it has gone away.
constexpr auto kStallLimit = std::chrono::seconds(5);

//! KSCATEGORY_SENSOR_CAMERA, for cameras that are hidden from ordinary programs.
constexpr GUID kSensorCamera = {0x24e552d7, 0x6523, 0x47f7, {0xa6, 0x47, 0xd3, 0x46, 0x5b, 0xf1, 0xf5, 0xca}};

//! The same as it appears at the end of a device interface path.
constexpr wchar_t kSensorCameraText[] = L"{24e552d7-6523-47f7-a647-d3465bf1f5ca}";

template <typename T> class ComPtr
{
	T *ptr = nullptr;

public:
	ComPtr() = default;
	ComPtr(const ComPtr &) = delete;
	ComPtr &
	operator=(const ComPtr &) = delete;
	~ComPtr()
	{
		reset();
	}
	void
	reset(T *next = nullptr)
	{
		T *old = ptr;
		ptr = next;
		if (old)
			old->Release();
	}
	T *
	get() const
	{
		return ptr;
	}
	T **
	put()
	{
		reset();
		return &ptr;
	}
	T *
	operator->() const
	{
		return ptr;
	}
	explicit operator bool() const
	{
		return ptr != nullptr;
	}
};

//! Recycles pixel storage. Frames keep it alive after the camera itself has been destroyed.
struct FramePool
{
	std::mutex mutex;
	std::vector<std::unique_ptr<std::vector<uint8_t>>> spare;

	std::unique_ptr<std::vector<uint8_t>>
	take(size_t size)
	{
		std::unique_ptr<std::vector<uint8_t>> storage;
		{
			std::lock_guard<std::mutex> lock(mutex);
			if (!spare.empty()) {
				storage = std::move(spare.back());
				spare.pop_back();
			}
		}
		if (!storage)
			storage = std::make_unique<std::vector<uint8_t>>();
		storage->resize(size);
		return storage;
	}

	void
	give(std::unique_ptr<std::vector<uint8_t>> storage)
	{
		std::lock_guard<std::mutex> lock(mutex);
		if (spare.size() < 16)
			spare.push_back(std::move(storage));
	}
};

struct PoolFrame
{
	struct xrt_frame base = {};
	std::unique_ptr<std::vector<uint8_t>> storage;
	std::shared_ptr<FramePool> pool;
};

void
pool_frame_destroy(struct xrt_frame *xf)
{
	auto *frame = static_cast<PoolFrame *>(xf->owner);
	frame->pool->give(std::move(frame->storage));
	delete frame;
}

struct Queue
{
	struct Item
	{
		HRESULT status;
		DWORD flags;
		LONGLONG time;
		IMFSample *sample; //!< Owned reference.
	};

	std::mutex mutex;
	std::condition_variable changed;
	std::deque<Item> items;
	uint64_t dropped = 0;
	bool closed = false;

	~Queue()
	{
		clear();
	}
	void
	clear()
	{
		for (auto &item : items) {
			if (item.sample)
				item.sample->Release();
		}
		items.clear();
	}
};

//! Called by Media Foundation on its own threads, only hands the sample over.
class ReaderCallback final : public IMFSourceReaderCallback
{
	std::atomic<ULONG> references{1};
	std::shared_ptr<Queue> queue;

public:
	explicit ReaderCallback(std::shared_ptr<Queue> queue) : queue(std::move(queue)) {}
	virtual ~ReaderCallback() = default;

	STDMETHODIMP
	QueryInterface(REFIID iid, void **out) override
	{
		if (!out)
			return E_POINTER;
		if (IsEqualIID(iid, __uuidof(IUnknown)) || IsEqualIID(iid, __uuidof(IMFSourceReaderCallback))) {
			*out = static_cast<IMFSourceReaderCallback *>(this);
			AddRef();
			return S_OK;
		}
		*out = nullptr;
		return E_NOINTERFACE;
	}
	STDMETHODIMP_(ULONG) AddRef() override
	{
		return ++references;
	}
	STDMETHODIMP_(ULONG) Release() override
	{
		ULONG left = --references;
		if (left == 0)
			delete this;
		return left;
	}
	STDMETHODIMP
	OnReadSample(HRESULT status, DWORD, DWORD flags, LONGLONG time, IMFSample *sample) override
	{
		std::lock_guard<std::mutex> lock(queue->mutex);
		if (queue->closed)
			return S_OK;
		if (sample)
			sample->AddRef();
		queue->items.push_back({status, flags, time, sample});
		queue->changed.notify_one();
		return S_OK;
	}
	STDMETHODIMP
	OnFlush(DWORD) override
	{
		return S_OK;
	}
	STDMETHODIMP
	OnEvent(DWORD, IMFMediaEvent *) override
	{
		return S_OK;
	}
};

//! Media Foundation and COM stay initialised as long as a camera object exists.
struct Runtime
{
	bool com = false;
	bool mf = false;

	bool
	start()
	{
		// S_FALSE and RPC_E_CHANGED_MODE leave COM usable, only the former needs balancing.
		com = SUCCEEDED(CoInitializeEx(nullptr, COINIT_MULTITHREADED));
		mf = SUCCEEDED(MFStartup(MF_VERSION, MFSTARTUP_LITE));
		return mf;
	}
	~Runtime()
	{
		if (mf)
			MFShutdown();
		if (com)
			CoUninitialize();
	}
};

struct Mode
{
	struct xrt_fs_mode base = {};
	DWORD type_index = 0;
	uint32_t numerator = 0;
	uint32_t denominator = 1;
};

} // namespace

/*!
 * @implements xrt_fs
 * @implements xrt_frame_node
 */
struct mf_fs
{
	struct xrt_fs base = {};
	struct xrt_frame_node node = {};

	std::wstring link;
	std::vector<Mode> modes;

	std::mutex stream_mutex; //!< Serialises start and stop.
	std::thread thread;
	std::atomic<bool> running{false};
	std::shared_ptr<Queue> queue;
	std::shared_ptr<FramePool> pool = std::make_shared<FramePool>();
	struct xrt_frame_sink *sink = nullptr;
};

static inline struct mf_fs *
mf_fs(struct xrt_fs *xfs)
{
	return reinterpret_cast<struct mf_fs *>(xfs);
}

static void
report(const char *what, HRESULT hr)
{
	if (hr == E_ACCESSDENIED) {
		MF_ERROR("%s: Windows denies camera access. Turn on Settings > Privacy > Camera > "
		         "'Allow desktop apps to access your camera'.",
		         what);
	} else {
		MF_ERROR("%s failed: 0x%08lx", what, (unsigned long)hr);
	}
}

static bool
is_sensor_camera(std::wstring link)
{
	for (wchar_t &c : link)
		c = (wchar_t)std::towlower(c);
	return link.find(kSensorCameraText) != std::wstring::npos;
}

static bool
open_reader(const std::wstring &link,
            const std::shared_ptr<Queue> &queue,
            ComPtr<IMFMediaSource> &source,
            ComPtr<IMFSourceReader> &reader)
{
	ComPtr<IMFAttributes> attributes;
	HRESULT hr = MFCreateAttributes(attributes.put(), 3);
	if (SUCCEEDED(hr))
		hr = attributes->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE,
		                         MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
	if (SUCCEEDED(hr))
		hr = attributes->SetString(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK, link.c_str());
	const bool sensor = is_sensor_camera(link);
	if (SUCCEEDED(hr) && sensor)
		hr = attributes->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_CATEGORY, kSensorCamera);
	if (FAILED(hr)) {
		report("Describing the camera", hr);
		return false;
	}

	hr = MFCreateDeviceSource(attributes.get(), source.put());
	if (FAILED(hr) && sensor) {
		report("Opening the camera as a sensor camera", hr);
		hr = attributes->DeleteItem(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_CATEGORY);
		if (SUCCEEDED(hr))
			hr = MFCreateDeviceSource(attributes.get(), source.put());
	}
	if (FAILED(hr)) {
		report("Opening the camera", hr);
		return false;
	}

	ComPtr<IMFAttributes> options;
	hr = MFCreateAttributes(options.put(), 3);
	if (SUCCEEDED(hr))
		hr = options->SetUINT32(MF_READWRITE_DISABLE_CONVERTERS, TRUE);
	if (SUCCEEDED(hr))
		hr = options->SetUINT32(MF_LOW_LATENCY, TRUE);
	if (SUCCEEDED(hr) && queue) {
		auto *callback = new ReaderCallback(queue);
		hr = options->SetUnknown(MF_SOURCE_READER_ASYNC_CALLBACK, callback);
		callback->Release();
	}
	if (SUCCEEDED(hr))
		hr = MFCreateSourceReaderFromMediaSource(source.get(), options.get(), reader.put());
	if (FAILED(hr)) {
		report("Creating the camera reader", hr);
		source->Shutdown();
		return false;
	}
	return true;
}

static void
list_modes(struct mf_fs *fs)
{
	ComPtr<IMFMediaSource> source;
	ComPtr<IMFSourceReader> reader;
	if (!open_reader(fs->link, nullptr, source, reader))
		return;

	for (DWORD index = 0;; index++) {
		ComPtr<IMFMediaType> type;
		HRESULT hr = reader->GetNativeMediaType(kStream, index, type.put());
		if (FAILED(hr)) {
			if (hr != MF_E_NO_MORE_TYPES)
				report("Listing the camera modes", hr);
			break;
		}
		GUID subtype = {};
		UINT32 width = 0, height = 0, numerator = 0, denominator = 1;
		if (FAILED(type->GetGUID(MF_MT_SUBTYPE, &subtype)) ||
		    FAILED(MFGetAttributeSize(type.get(), MF_MT_FRAME_SIZE, &width, &height)))
			continue;
		MFGetAttributeRatio(type.get(), MF_MT_FRAME_RATE, &numerator, &denominator);
		MF_INFO("Camera mode %lu: %.4s (%08lx) %ux%u %u/%u", (unsigned long)index,
		        (const char *)&subtype.Data1, (unsigned long)subtype.Data1, width, height, numerator,
		        denominator);

		Mode mode;
		if (IsEqualGUID(subtype, MFVideoFormat_YUY2))
			mode.base.format = XRT_FORMAT_YUYV422;
		else if (IsEqualGUID(subtype, MFVideoFormat_UYVY))
			mode.base.format = XRT_FORMAT_UYVY422;
		else
			continue; // Compressed formats would need a decoder that this driver does not ship.
		mode.base.width = width;
		mode.base.height = height;
		mode.base.stereo_format = XRT_STEREO_FORMAT_NONE;
		mode.type_index = index;
		mode.numerator = numerator;
		mode.denominator = denominator ? denominator : 1;
		fs->modes.push_back(mode);
	}
	reader.reset();
	source->Shutdown();
}

static void
push_sample(struct mf_fs *fs, const Mode &mode, uint64_t sequence, LONGLONG time, IMFSample *sample)
{
	ComPtr<IMFMediaBuffer> buffer;
	DWORD count = 0;
	HRESULT hr = sample->GetBufferCount(&count);
	if (SUCCEEDED(hr))
		hr = count == 1 ? sample->GetBufferByIndex(0, buffer.put())
		                : sample->ConvertToContiguousBuffer(buffer.put());
	BYTE *data = nullptr;
	DWORD length = 0;
	if (SUCCEEDED(hr))
		hr = buffer->Lock(&data, nullptr, &length);
	if (FAILED(hr)) {
		MF_WARN("Could not read a camera frame: 0x%08lx", (unsigned long)hr);
		return;
	}

	auto frame = std::make_unique<PoolFrame>();
	const size_t stride = (size_t)mode.base.width * 2;
	const size_t size = stride * mode.base.height;
	if (length >= size) {
		frame->pool = fs->pool;
		frame->storage = fs->pool->take(size);
		memcpy(frame->storage->data(), data, size);
	}
	buffer->Unlock();
	if (!frame->storage) {
		MF_DEBUG("Dropping a short camera frame of %lu bytes", (unsigned long)length);
		return;
	}

	struct xrt_frame *xf = nullptr;
	struct xrt_frame *base = &frame->base;
	base->owner = frame.get();
	base->destroy = pool_frame_destroy;
	base->width = mode.base.width;
	base->height = mode.base.height;
	base->format = mode.base.format;
	base->stereo_format = mode.base.stereo_format;
	base->stride = stride;
	base->size = size;
	base->data = frame->storage->data();
	base->source_id = fs->base.source_id;
	base->source_sequence = sequence;
	// Media Foundation stamps live samples with the performance counter in 100 ns units.
	base->timestamp = time * 100;
	base->source_timestamp = base->timestamp;

	xrt_frame_reference(&xf, base);
	frame.release(); // Now owned by the reference count.
	fs->sink->push_frame(fs->sink, xf);
	xrt_frame_reference(&xf, nullptr);
}

static void
stream_loop(struct mf_fs *fs, Mode mode, std::shared_ptr<Queue> queue, std::shared_ptr<std::promise<bool>> started)
{
	Runtime runtime;
	ComPtr<IMFMediaSource> source;
	ComPtr<IMFSourceReader> reader;
	ComPtr<IMFMediaType> type;

	bool ok = runtime.start() && open_reader(fs->link, queue, source, reader);
	HRESULT hr = S_OK;
	if (ok) {
		hr = reader->SetStreamSelection((DWORD)MF_SOURCE_READER_ALL_STREAMS, FALSE);
		if (SUCCEEDED(hr))
			hr = reader->SetStreamSelection(kStream, TRUE);
		if (SUCCEEDED(hr))
			hr = reader->GetNativeMediaType(kStream, mode.type_index, type.put());
		if (SUCCEEDED(hr))
			hr = reader->SetCurrentMediaType(kStream, nullptr, type.get());
		for (int i = 0; SUCCEEDED(hr) && i < kRequests; i++)
			hr = reader->ReadSample(kStream, 0, nullptr, nullptr, nullptr, nullptr);
		if (FAILED(hr)) {
			report("Starting the camera", hr);
			ok = false;
		}
	}
	fs->running = ok;
	started->set_value(ok);

	DWORD task = 0;
	HANDLE scheduling = ok ? AvSetMmThreadCharacteristicsW(L"Capture", &task) : nullptr;

	uint64_t sequence = 0;
	// How long a frame takes from its Media Foundation time stamp to this thread.
	double age_sum_ms = 0, age_max_ms = 0;
	uint32_t age_count = 0;
	auto last_frame = std::chrono::steady_clock::now();
	while (ok && fs->running) {
		Queue::Item item = {};
		{
			std::unique_lock<std::mutex> lock(queue->mutex);
			queue->changed.wait_for(lock, std::chrono::milliseconds(100),
			                        [&] { return !queue->items.empty(); });
			if (queue->items.empty()) {
				if (std::chrono::steady_clock::now() - last_frame > kStallLimit) {
					MF_ERROR("The camera stopped delivering frames");
					break;
				}
				continue;
			}
			item = queue->items.front();
			queue->items.pop_front();
		}
		ComPtr<IMFSample> sample;
		sample.reset(item.sample);

		if (FAILED(item.status) ||
		    (item.flags & (MF_SOURCE_READERF_ERROR | MF_SOURCE_READERF_ENDOFSTREAM)) != 0) {
			MF_ERROR("Camera stream ended: 0x%08lx flags 0x%lx", (unsigned long)item.status,
			         (unsigned long)item.flags);
			break;
		}

		// Replace the finished request before spending time on the frame.
		hr = reader->ReadSample(kStream, 0, nullptr, nullptr, nullptr, nullptr);
		if (FAILED(hr)) {
			report("Reading the camera", hr);
			break;
		}
		if (!sample)
			continue; // A stream tick, there is no picture with it.

		sequence++;
		last_frame = std::chrono::steady_clock::now();
		const double age_ms = (double)(os_monotonic_get_ns() - item.time * 100) / 1e6;
		age_sum_ms += age_ms;
		age_max_ms = std::max(age_max_ms, age_ms);
		if (++age_count == 1800) {
			MF_INFO("Camera frames arrive %.1f ms after their time stamp on average, %.1f ms at most",
			        age_sum_ms / age_count, age_max_ms);
			age_sum_ms = age_max_ms = 0;
			age_count = 0;
		}
		size_t waiting;
		{
			std::lock_guard<std::mutex> lock(queue->mutex);
			waiting = queue->items.size();
		}
		if (waiting > kMaxQueued) {
			if ((queue->dropped++ % 60) == 0)
				MF_WARN("Camera frames are handled too slowly, skipping (%llu so far)",
				        (unsigned long long)queue->dropped);
			continue;
		}
		push_sample(fs, mode, sequence, item.time, sample.get());
	}

	{
		std::lock_guard<std::mutex> lock(queue->mutex);
		queue->closed = true;
		queue->clear();
	}
	// Releasing the reader waits for its callbacks, shutting the source down frees the device.
	reader.reset();
	if (source)
		source->Shutdown();
	source.reset();
	if (scheduling)
		AvRevertMmThreadCharacteristics(scheduling);
	fs->running = false;
}


/*
 *
 * xrt_fs functions.
 *
 */

static bool
mf_fs_enumerate_modes(struct xrt_fs *xfs, struct xrt_fs_mode **out_modes, uint32_t *out_count)
{
	struct mf_fs *fs = mf_fs(xfs);
	if (fs->modes.empty())
		return false;
	struct xrt_fs_mode *modes = U_TYPED_ARRAY_CALLOC(struct xrt_fs_mode, fs->modes.size());
	if (modes == nullptr)
		return false;
	for (size_t i = 0; i < fs->modes.size(); i++)
		modes[i] = fs->modes[i].base;
	*out_modes = modes;
	*out_count = (uint32_t)fs->modes.size();
	return true;
}

static bool
mf_fs_configure_capture(struct xrt_fs *xfs, struct xrt_fs_capture_parameters *cp)
{
	(void)xfs;
	(void)cp;
	return false;
}

static bool
mf_fs_stream_start(struct xrt_fs *xfs,
                   struct xrt_frame_sink *xs,
                   enum xrt_fs_capture_type capture_type,
                   uint32_t descriptor_index)
{
	(void)capture_type;
	struct mf_fs *fs = mf_fs(xfs);
	std::lock_guard<std::mutex> lock(fs->stream_mutex);
	if (descriptor_index >= fs->modes.size() || fs->thread.joinable())
		return false;

	fs->sink = xs;
	fs->queue = std::make_shared<Queue>();
	auto started = std::make_shared<std::promise<bool>>();
	auto result = started->get_future();
	fs->thread = std::thread(stream_loop, fs, fs->modes[descriptor_index], fs->queue, started);
	if (!result.get()) {
		fs->thread.join();
		return false;
	}
	return true;
}

static bool
mf_fs_stream_stop(struct xrt_fs *xfs)
{
	struct mf_fs *fs = mf_fs(xfs);
	std::lock_guard<std::mutex> lock(fs->stream_mutex);
	fs->running = false;
	if (fs->thread.joinable()) {
		fs->queue->changed.notify_all();
		fs->thread.join();
	}
	return true;
}

static bool
mf_fs_is_running(struct xrt_fs *xfs)
{
	return mf_fs(xfs)->running;
}

static void
mf_fs_node_break_apart(struct xrt_frame_node *node)
{
	struct mf_fs *fs = static_cast<struct mf_fs *>(container_of(node, struct mf_fs, node));
	mf_fs_stream_stop(&fs->base);
}

static void
mf_fs_node_destroy(struct xrt_frame_node *node)
{
	struct mf_fs *fs = static_cast<struct mf_fs *>(container_of(node, struct mf_fs, node));
	mf_fs_stream_stop(&fs->base);
	delete fs; // Outstanding frames hold the pool themselves.
}

extern "C" struct xrt_fs *
mf_fs_create(struct xrt_frame_context *xfctx,
             const wchar_t *symbolic_link,
             const char *product,
             const char *manufacturer,
             const char *serial)
{
	auto fs = std::make_unique<struct mf_fs>();
	fs->link = symbolic_link;
	fs->base.enumerate_modes = mf_fs_enumerate_modes;
	fs->base.configure_capture = mf_fs_configure_capture;
	fs->base.stream_start = mf_fs_stream_start;
	fs->base.stream_stop = mf_fs_stream_stop;
	fs->base.is_running = mf_fs_is_running;
	fs->node.break_apart = mf_fs_node_break_apart;
	fs->node.destroy = mf_fs_node_destroy;
	snprintf(fs->base.name, sizeof(fs->base.name), "%s", product);
	snprintf(fs->base.product, sizeof(fs->base.product), "%s", product);
	snprintf(fs->base.manufacturer, sizeof(fs->base.manufacturer), "%s", manufacturer);
	snprintf(fs->base.serial, sizeof(fs->base.serial), "%s", serial);

	// The last part of the link is the category that the camera was found in.
	const wchar_t *category = wcsrchr(symbolic_link, L'#');
	MF_INFO("Opening camera %s through %ls", product, category ? category + 1 : symbolic_link);

	// A separate thread keeps COM initialisation away from the caller, which can be vrserver's own.
	std::thread([&] {
		Runtime runtime;
		if (runtime.start())
			list_modes(fs.get());
		else
			MF_ERROR("Media Foundation did not start");
	}).join();
	if (fs->modes.empty()) {
		MF_ERROR("The camera offers no usable format");
		return nullptr;
	}

	xrt_frame_context_add(xfctx, &fs->node);
	return &fs.release()->base;
}
