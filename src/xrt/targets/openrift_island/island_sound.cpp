// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Calculates the island's sounds and plays them.
 */
#include "island_sound.hpp"

#include <windows.h>

#include <audioclient.h>
#include <mmdeviceapi.h>
#include <wrl/client.h>

#include <algorithm>
#include <cstdio>
#include <string>

namespace island {

namespace {

constexpr float kStep = 1.f / Soundscape::kRate;

//! Noise that is different for each seed.
struct Dice
{
	uint32_t state;

	explicit Dice(uint32_t seed) : state(seed * 2654435769u + 12345u) {}
	float
	unit()
	{
		state ^= state << 13, state ^= state >> 17, state ^= state << 5;
		return float(state >> 8) / float(1 << 24);
	}
	float
	noise()
	{
		return unit() * 2 - 1;
	}
	float
	between(float a, float b)
	{
		return a + (b - a) * unit();
	}
};

//! Lets low, middle or high tones through, state variable form. Stays calm while its tone changes.
struct Filter
{
	float a = 0, b = 0, g = 0, k = 1, h = 0;

	void
	set(float tone, float sharp = 0.7f)
	{
		g = std::tan(kPi * std::fmin(tone, 20000.f) * kStep);
		k = 1 / sharp;
		h = 1 / (1 + g * (g + k));
	}
	struct Parts
	{
		float low, middle, high;
	};
	Parts
	pass(float x)
	{
		const float high = (x - (g + k) * a - b) * h, middle = g * high + a, low = g * middle + b;
		a = g * high + middle;
		b = g * middle + low;
		return {low, middle, high};
	}
};

float
rise_and_fall(float t, float rise, float length)
{
	return t <= 0 || t >= length ? 0 : std::fmin(1.f, t / rise) * 0.5f * (1 + std::cos(kPi * std::fmin(1.f, std::fmax(0.f, (t - rise) / (length - rise)))));
}

using Sample = std::vector<float>;

Sample
empty(float seconds)
{
	return Sample(size_t(seconds * Soundscape::kRate), 0.f);
}

//! The loudest value becomes @p peak.
Sample
levelled(Sample s, float peak)
{
	float most = 1e-9f;
	for (float v : s)
		most = std::fmax(most, std::fabs(v));
	for (float &v : s)
		v *= peak / most;
	return s;
}

//! Some cries that fall in tone, rough and with a strong middle, as those of a gull.
Sample
make_gull(Dice &dice)
{
	const int cries = 2 + int(dice.unit() * 4);
	Sample out = empty(0.2f + 0.52f * float(cries));
	float at = 0;
	const float voice = dice.between(0.9f, 1.12f);
	for (int c = 0; c < cries; c++) {
		const float length = dice.between(0.26f, 0.44f) * (c == 0 ? 1.25f : 1.f), top = voice * dice.between(1180, 1330);
		Filter mouth, throat;
		float phase = 0, flutter = 0;
		for (size_t i = size_t(at * Soundscape::kRate); i < out.size(); i++) {
			const float t = float(i) * kStep - at, u = t / length;
			if (u >= 1)
				break;
			// Quickly up, held, and down at the end.
			const float tone = top * (0.62f + 0.38f * smooth(0, 0.16f, u) - 0.36f * smooth(0.45f, 1, u)) * (1 + 0.012f * std::sin(flutter));
			flutter += 2 * kPi * 31 * kStep;
			phase += tone * kStep;
			phase -= std::floor(phase);
			float v = 0;
			for (int h = 1; h <= 7; h++)
				v += std::sin(2 * kPi * float(h) * phase) / std::pow(float(h), 0.8f);
			v *= 1 + 0.35f * std::sin(flutter * 1.9f);
			mouth.set(1500 + 1900 * std::sin(kPi * std::pow(u, 0.7f)), 2.2f);
			throat.set(700);
			v = mouth.pass(v + 0.10f * dice.noise()).middle;
			out[i] += throat.pass(v).high * rise_and_fall(t, 0.025f, length) * (1 - 0.09f * float(c));
		}
		at += length + dice.between(0.05f, 0.13f);
	}
	return levelled(std::move(out), 0.5f);
}

//! Whistled notes that slide, one little phrase.
Sample
make_song(Dice &dice)
{
	Sample out = empty(1.9f);
	const int notes = 4 + int(dice.unit() * 5);
	const float middle = dice.between(3100, 4300);
	float at = 0, phase = 0;
	float tone = 1, slide = 0, length = 0;
	for (int n = 0; n < notes && at < 1.7f; n++) {
		if (n == 0 || dice.unit() < 0.6f) // Otherwise the note before comes again.
			tone = dice.between(0.8f, 1.3f), slide = dice.between(-0.28f, 0.28f), length = dice.between(0.05f, 0.17f);
		const float trill = dice.unit() < 0.25f ? 0.05f : 0.f;
		for (size_t i = size_t(at * Soundscape::kRate); i < out.size(); i++) {
			const float t = float(i) * kStep - at, u = t / length;
			if (u >= 1)
				break;
			phase += middle * tone * (1 + slide * (u - 0.5f) + trill * std::sin(2 * kPi * 38 * t)) * kStep;
			phase -= std::floor(phase);
			out[i] += (std::sin(2 * kPi * phase) + 0.12f * std::sin(4 * kPi * phase)) * rise_and_fall(t, 0.012f, length);
		}
		at += length + dice.between(0.03f, 0.10f);
	}
	return levelled(std::move(out), 0.5f);
}

void
add_bubble(Sample &out, float at, float tone, float length, float strength)
{
	float phase = 0;
	for (size_t i = size_t(at * Soundscape::kRate); i < out.size(); i++) {
		const float t = float(i) * kStep - at;
		if (t >= length)
			break;
		phase += tone * (1 + 0.9f * t / length) * kStep;
		out[i] += strength * std::sin(2 * kPi * phase) * rise_and_fall(t, 0.004f, length) * std::exp(-3 * t / length);
	}
}

Sample
make_splash(Dice &dice)
{
	Sample out = empty(0.9f);
	Filter body, spray;
	for (size_t i = 0; i < out.size(); i++) {
		const float t = float(i) * kStep;
		body.set(500 + 1500 * std::exp(-9 * t), 0.8f);
		spray.set(3200);
		const float n = dice.noise();
		out[i] = body.pass(n).middle * std::fmin(1.f, t / 0.006f) * std::exp(-8.5f * t) +
		         0.30f * spray.pass(n).high * std::fmin(1.f, t / 0.03f) * std::exp(-5.5f * t) * rise_and_fall(t, 0.03f, 0.9f);
	}
	for (int i = 0; i < 9; i++)
		add_bubble(out, dice.between(0.04f, 0.6f), dice.between(420, 1300), dice.between(0.03f, 0.08f), dice.between(0.1f, 0.3f));
	return levelled(std::move(out), 0.6f);
}

Sample
make_lap(Dice &dice)
{
	Sample out = empty(0.5f);
	Filter soft;
	soft.set(620, 0.9f);
	for (size_t i = 0; i < out.size(); i++)
		out[i] = 0.35f * soft.pass(dice.noise()).middle * rise_and_fall(float(i) * kStep, 0.09f, 0.42f);
	for (int i = 0; i < 4; i++)
		add_bubble(out, dice.between(0.02f, 0.3f), dice.between(240, 620), dice.between(0.05f, 0.11f), dice.between(0.15f, 0.45f));
	return levelled(std::move(out), 0.35f);
}

Sample
make_step(Dice &dice)
{
	Sample out = empty(0.5f);
	Filter sand;
	for (size_t i = 0; i < out.size(); i++) {
		const float t = float(i) * kStep;
		sand.set(1500 + 900 * std::sin(kPi * t / 0.5f), 0.7f);
		// Grains, not an even hiss.
		const float grain = dice.unit() > 0.86f ? dice.noise() : 0;
		out[i] = sand.pass(grain).middle * rise_and_fall(t, 0.16f, 0.46f);
	}
	return levelled(std::move(out), 0.16f);
}

//! A hum with a small mouth. Notes are pairs of a tone and a length.
Sample
make_hum(std::initializer_list<std::array<float, 2>> notes, float strength)
{
	float seconds = 0.15f;
	for (const auto &n : notes)
		seconds += n[1];
	Sample out = empty(seconds);
	Filter mouth;
	float at = 0, phase = 0, before = (*notes.begin())[0] * 0.85f;
	for (const auto &[tone, length] : notes) {
		for (size_t i = size_t(at * Soundscape::kRate); i < out.size(); i++) {
			const float t = float(i) * kStep - at;
			if (t >= length)
				break;
			const float now = before + (tone - before) * smooth(0, 0.07f, t);
			phase += now * (1 + 0.010f * std::sin(2 * kPi * 6 * t)) * kStep;
			phase -= std::floor(phase);
			float v = 0;
			for (int h = 1; h <= 5; h++)
				v += std::sin(2 * kPi * float(h) * phase) / float(h * h);
			mouth.set(500 + 700 * std::sin(kPi * t / length), 1.2f);
			out[i] += mouth.pass(v).low * rise_and_fall(t, 0.05f, length);
		}
		before = tone;
		at += length * 0.92f;
	}
	return levelled(std::move(out), strength);
}

Sample
make_jump(Dice &dice)
{
	Sample out = empty(0.32f);
	Filter air;
	for (size_t i = 0; i < out.size(); i++) {
		const float u = float(i) / float(out.size());
		air.set(500 + 1700 * std::sin(kPi * u), 1.3f);
		out[i] = air.pass(dice.noise()).middle * rise_and_fall(u, 0.35f, 1);
	}
	return levelled(std::move(out), 0.22f);
}

struct Ears
{
	float gain[2];
	float late[2]; //!< Samples.
	float tone;    //!< Above this it is dull.
};

//! How a place sounds from where the head is. @p near_by is how far away it has lost half its strength.
Ears
ears_for(const Pose &head, Vec at, float near_by)
{
	const Vec to = at - head.place();
	const float distance = std::sqrt(dot(to, to)), one = 1 / std::fmax(distance, 0.1f);
	const float right = (to.x * head.m[0][0] + to.y * head.m[1][0] + to.z * head.m[2][0]) * one;
	const float behind = (to.x * head.m[0][2] + to.y * head.m[1][2] + to.z * head.m[2][2]) * one;
	const float strength = near_by / (near_by + distance);
	Ears e;
	// The far ear is in the shadow of the head.
	e.gain[0] = strength * std::sqrt(0.5f - 0.42f * right);
	e.gain[1] = strength * std::sqrt(0.5f + 0.42f * right);
	e.late[0] = std::fmax(0.f, right) * 0.00062f * Soundscape::kRate;
	e.late[1] = std::fmax(0.f, -right) * 0.00062f * Soundscape::kRate;
	e.tone = 14000 / (1 + distance / 45) * (behind > 0 ? 1 - 0.45f * behind : 1);
	return e;
}

} // namespace

struct Soundscape::Impl
{
	struct Playing
	{
		const Sample *sample = nullptr;
		Vec at;
		double place = 0;
		float speed = 1, strength = 1, near_by = 8;
		float gain[2] = {-1, -1};
		Filter dull[2];
	};
	//! A part of the beach. Each has waves of its own.
	struct Beach
	{
		Vec at;
		Dice dice{1};
		float since = 0, period = 8, strength = 1;
		float gain[2] = {};
		Filter rush, hiss, deep, dull[2];
	};

	std::array<std::vector<Sample>, size_t(Noise::Count)> samples;
	std::array<Playing, 24> playing;
	std::vector<Beach> beaches;
	Dice wind_dice{77};
	Filter wind[2], leaves[2];
	float gust = 0.4f, gust_to = 0.6f, volume = 0;
	double wind_time = 0;

	explicit Impl(const Surroundings &around)
	{
		Dice dice(4711);
		auto fill = [&](Noise noise, int count, auto make) {
			for (int i = 0; i < count; i++)
				samples[size_t(noise)].push_back(make(dice));
		};
		fill(Noise::Gull, 5, make_gull);
		fill(Noise::Song, 8, make_song);
		fill(Noise::Splash, 3, make_splash);
		fill(Noise::Lap, 5, make_lap);
		fill(Noise::Step, 4, make_step);
		fill(Noise::Jump, 1, make_jump);
		samples[size_t(Noise::Coo)] = {make_hum({{330, 0.22f}, {440, 0.38f}}, 0.32f), make_hum({{392, 0.20f}, {349, 0.16f}, {466, 0.34f}}, 0.32f),
		                               make_hum({{294, 0.55f}}, 0.30f)};
		samples[size_t(Noise::Joy)] = {make_hum({{392, 0.17f}, {494, 0.17f}, {587, 0.17f}, {784, 0.24f}, {587, 0.15f}, {784, 0.50f}}, 0.42f)};
		for (int i = 0; i < 6; i++) {
			Beach b;
			const float a = 2 * kPi * (float(i) + 0.3f) / 6, r = around.shore_at(a);
			b.at = {r * std::cos(a), kWater, -r * std::sin(a)};
			b.dice = Dice(100 + uint32_t(i));
			b.period = b.dice.between(6, 10);
			b.since = b.dice.between(0, b.period);
			b.strength = b.dice.between(0.6f, 1);
			beaches.push_back(b);
		}
	}

	void
	play(const Heard &heard)
	{
		const auto &choice = samples[size_t(heard.noise)];
		if (choice.empty())
			return;
		// A new sound takes the place of the one that is nearest to its end.
		Playing *slot = &playing[0];
		auto left = [](const Playing &p) { return p.sample ? double(p.sample->size()) - p.place : -1; };
		for (Playing &p : playing)
			if (left(p) < left(*slot))
				slot = &p;
		*slot = {};
		slot->sample = &choice[heard.seed % choice.size()];
		slot->at = heard.at;
		slot->strength = heard.strength;
		slot->speed = 0.94f + 0.12f * float((heard.seed * 2654435769u) >> 24) / 255;
		switch (heard.noise) {
		case Noise::Gull: slot->near_by = 12; break;
		case Noise::Song: slot->near_by = 5, slot->strength *= 0.55f; break;
		case Noise::Splash: slot->near_by = 6; break;
		case Noise::Lap: slot->near_by = 2.0f; break;
		case Noise::Step: slot->near_by = 1.6f; break;
		case Noise::Jump: slot->near_by = 50; break;
		default: slot->near_by = 3; break;
		}
	}

	void
	sound(Playing &p, float *out, int frames, const Pose &head)
	{
		const Ears ears = ears_for(head, p.at, p.near_by);
		const Sample &s = *p.sample;
		float gain[2], step[2];
		for (int e = 0; e < 2; e++) {
			const float to = ears.gain[e] * p.strength;
			gain[e] = p.gain[e] < 0 ? to : p.gain[e];
			step[e] = (to - gain[e]) / float(frames);
			p.gain[e] = to;
			p.dull[e].set(ears.tone);
		}
		for (int i = 0; i < frames; i++, p.place += p.speed)
			for (int e = 0; e < 2; e++) {
				const double at = p.place - ears.late[e];
				const auto n = size_t(std::fmax(0.0, at));
				float v = 0;
				if (at >= 0 && n + 1 < s.size())
					v = s[n] + (s[n + 1] - s[n]) * float(at - double(n));
				out[2 * i + e] += p.dull[e].pass(v).low * (gain[e] += step[e]);
			}
		if (p.place > double(s.size()) + 64)
			p.sample = nullptr;
	}

	void
	sound(Beach &b, float *out, int frames, const Pose &head)
	{
		const Ears ears = ears_for(head, b.at, 5);
		b.since += float(frames) * kStep;
		if (b.since > b.period) {
			b.since -= b.period;
			b.period = b.dice.between(6, 11);
			b.strength = b.dice.between(0.45f, 1);
		}
		// It comes in, breaks, and runs back through the sand with a hiss.
		const float t = b.since, come = smooth(0, 1.9f, t) * std::exp(-0.75f * std::fmax(0.f, t - 1.7f)) * b.strength;
		const float back = smooth(1.8f, 3.2f, t) * (1 - smooth(3.4f, 5.9f, t)) * b.strength;
		b.rush.set(260 + 1500 * come, 0.75f);
		b.hiss.set(3000 - 900 * back, 0.6f);
		b.deep.set(150, 0.7f);
		float step[2];
		for (int e = 0; e < 2; e++) {
			step[e] = (ears.gain[e] - b.gain[e]) / float(frames);
			b.dull[e].set(ears.tone);
		}
		for (int i = 0; i < frames; i++) {
			const float n = b.dice.noise();
			const float v = b.rush.pass(n).low * (0.10f + 0.85f * come) + b.hiss.pass(n).middle * 0.16f * back + b.deep.pass(n).low * 0.5f;
			for (int e = 0; e < 2; e++)
				out[2 * i + e] += b.dull[e].pass(v).low * (b.gain[e] += step[e]);
		}
	}

	void
	blow(float *out, int frames)
	{
		// Gusts of some seconds, not from any one side.
		wind_time += double(frames) * kStep;
		if (wind_time > 3) {
			wind_time = 0;
			gust_to = wind_dice.between(0.15f, 1);
		}
		gust += (gust_to - gust) * (1 - std::exp(-float(frames) * kStep / 1.6f));
		for (int e = 0; e < 2; e++) {
			wind[e].set(260 + 260 * gust, 0.9f);
			leaves[e].set(4200, 0.5f);
		}
		for (int i = 0; i < frames; i++)
			for (int e = 0; e < 2; e++) {
				const float n = wind_dice.noise();
				out[2 * i + e] += wind[e].pass(n).middle * 0.055f * (0.3f + gust) + leaves[e].pass(n).middle * 0.020f * gust * gust;
			}
	}
};

Soundscape::Soundscape(const Surroundings &around) : impl(std::make_unique<Impl>(around)) {}

Soundscape::~Soundscape() = default;

void
Soundscape::play(const Heard &heard)
{
	impl->play(heard);
}

void
Soundscape::render(float *out, int frames, const Pose &head, float volume)
{
	std::fill(out, out + 2 * size_t(frames), 0.f);
	for (auto &b : impl->beaches)
		impl->sound(b, out, frames, head);
	impl->blow(out, frames);
	for (auto &p : impl->playing)
		if (p.sample)
			impl->sound(p, out, frames, head);
	// The ear hears half as loud where the setting says half. Changes take a tenth of a second.
	const float to = volume * volume, before = impl->volume;
	impl->volume = before + std::clamp(to - before, -float(frames) * kStep * 10, float(frames) * kStep * 10);
	for (int i = 0; i < 2 * frames; i++) {
		const float v = 2 * out[i] * (before + (impl->volume - before) * float(i / 2) / float(frames));
		out[i] = v / (1 + std::fabs(v) * 0.25f); // Never harsh, whatever comes together.
	}
}


/*
 * The device
 */

using Microsoft::WRL::ComPtr;

Speaker::Speaker(const Surroundings &a, void (*l)(const char *)) : around(a), log(l), thread([this] { run(); }) {}

Speaker::~Speaker()
{
	leave = true;
	thread.join();
}

void
Speaker::update(const Pose &h, float v, const std::vector<Heard> &heard)
{
	const std::lock_guard lock(mutex);
	head = h;
	volume = v;
	updated_ms = GetTickCount64();
	if (v > 0 && waiting.size() < 32)
		waiting.insert(waiting.end(), heard.begin(), heard.end());
}

void
Speaker::run()
{
	const HRESULT com = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
	SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL);
	// Takes a moment, which the first pictures do not wait for.
	Soundscape sounds(around);
	int wait = 5;
	while (!leave) {
		// No device is open while the sound is off.
		if (wanted() && !play_on_device(sounds)) {
			for (int i = 0; i < wait * 10 && !leave; i++)
				Sleep(100);
			wait = std::min(wait * 2, 60);
		}
		Sleep(50);
	}
	if (SUCCEEDED(com))
		CoUninitialize();
}

//! Whether the sound is on and somebody sees pictures.
bool
Speaker::wanted()
{
	const std::lock_guard lock(mutex);
	const bool yes = volume > 0 && GetTickCount64() - updated_ms < 1000;
	if (!yes)
		waiting.clear();
	return yes;
}

//! Returns false when that failed, and true when the device has changed or the sound is off.
bool
Speaker::play_on_device(Soundscape &sounds)
{
	auto failed = [&](const char *what, HRESULT result) {
		char text[120];
		snprintf(text, sizeof(text), "sound: %s, error 0x%08lx\n", what, (unsigned long)result);
		log(text);
		return false;
	};
	ComPtr<IMMDeviceEnumerator> devices;
	HRESULT result = CoCreateInstance(__uuidof(MMDeviceEnumerator), nullptr, CLSCTX_ALL, IID_PPV_ARGS(&devices));
	if (FAILED(result))
		return failed("Windows Audio", result);
	auto current = [&](ComPtr<IMMDevice> &device) {
		std::wstring name;
		wchar_t *id = nullptr;
		if (SUCCEEDED(devices->GetDefaultAudioEndpoint(eRender, eConsole, &device)) && SUCCEEDED(device->GetId(&id))) {
			name = id;
			CoTaskMemFree(id);
		}
		return name;
	};
	ComPtr<IMMDevice> device;
	const std::wstring name = current(device);
	if (name.empty())
		return failed("there is no device", E_FAIL);
	ComPtr<IAudioClient> client;
	ComPtr<IAudioRenderClient> output;
	if (FAILED(result = device->Activate(__uuidof(IAudioClient), CLSCTX_ALL, nullptr, &client)))
		return failed("the device", result);
	WAVEFORMATEX format = {};
	format.wFormatTag = WAVE_FORMAT_IEEE_FLOAT;
	format.nChannels = 2;
	format.nSamplesPerSec = Soundscape::kRate;
	format.wBitsPerSample = 32;
	format.nBlockAlign = 8;
	format.nAvgBytesPerSec = Soundscape::kRate * 8;
	const HANDLE due = CreateEventW(nullptr, FALSE, FALSE, nullptr);
	struct Closer
	{
		HANDLE handle;
		~Closer() { CloseHandle(handle); }
	} closer{due};
	// Windows converts to what the device needs.
	const DWORD flags = AUDCLNT_STREAMFLAGS_EVENTCALLBACK | AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM | AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY;
	UINT32 room = 0;
	if (FAILED(result = client->Initialize(AUDCLNT_SHAREMODE_SHARED, flags, 600000, 0, &format, nullptr)) ||
	    FAILED(result = client->SetEventHandle(due)) || FAILED(result = client->GetBufferSize(&room)) ||
	    FAILED(result = client->GetService(IID_PPV_ARGS(&output))) || FAILED(result = client->Start()))
		return failed("the stream", result);
	log("sound: plays\n");

	uint64_t next_look = GetTickCount64() + 2000, silent_since = 0;
	while (true) {
		WaitForSingleObject(due, 200);
		Pose ear;
		float loud = 0;
		const uint64_t now = GetTickCount64();
		{
			const std::lock_guard lock(mutex);
			ear = head;
			loud = now - updated_ms < 1000 ? volume : 0;
			for (const Heard &one : waiting)
				sounds.play(one);
			waiting.clear();
		}
		if (leave)
			loud = 0;
		UINT32 filled = 0;
		if (FAILED(client->GetCurrentPadding(&filled)))
			return true; // The device is gone. The next one is looked for.
		if (const UINT32 frames = room - filled) {
			BYTE *data = nullptr;
			if (FAILED(output->GetBuffer(frames, &data)))
				return true;
			sounds.render(reinterpret_cast<float *>(data), int(frames), ear, loud);
			output->ReleaseBuffer(frames, 0);
		}
		// After the sound has faded out.
		silent_since = loud > 0 ? 0 : silent_since ? silent_since : now;
		if (silent_since && now - silent_since > (leave ? 80u : 400u)) {
			client->Stop();
			return true;
		}
		if (now >= next_look) {
			next_look = now + 2000;
			ComPtr<IMMDevice> other;
			if (const auto now_used = current(other); !now_used.empty() && now_used != name) {
				client->Stop();
				log("sound: another device\n");
				return true;
			}
		}
	}
}

} // namespace island
