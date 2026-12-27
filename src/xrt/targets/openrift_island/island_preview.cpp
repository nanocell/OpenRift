// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Draws the moving island without a headset, to look at it and to measure it.
 *
 * island-preview film FOLDER SECONDS WIDTH HEIGHT   raw RGBA frames, 30 per second, to standard output
 * island-preview picture FOLDER TIME WIDTH HEIGHT YAW PITCH [X Y Z]   one raw RGBA picture to standard output
 * island-preview pet FOLDER SECONDS WIDTH HEIGHT    a film of somebody who goes to the turtle and pets it
 * island-preview walk FOLDER SECONDS WIDTH HEIGHT   a film of somebody who aims at places, and goes to the jetty
 * island-preview hands FOLDER SECONDS WIDTH HEIGHT  a film of both hands, whose fingers move one after the other
 * island-preview sky FOLDER SECONDS WIDTH HEIGHT    a film of the sky ahead
 * island-preview sound FOLDER SECONDS [KIND]        48000 stereo floats a second, everything or one kind of noise
 * island-preview speed FOLDER WIDTH HEIGHT DEGREES RATE [CARD]   how long two eyes of that size take while the
 *                              head turns by so many degrees a second, RATE pictures a second or 0 for all it can do
 *
 * island-preview logo FOLDER TIME WIDTH HEIGHT YAW PITCH X Y Z ANGLE FROM TO STRENGTH LINE   one raw RGBA picture with
 *                              the edges of the triangles, which fade between FROM and TO metres. ANGLE is up and down.
 *
 * FOLDER is resources/environments/island.
 */
#include "island_hand.hpp"
#include "island_scene.hpp"
#include "island_sound.hpp"
#include "island_walk.hpp"

#include <dxgi.h>
#include <fcntl.h>
#include <io.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

using namespace island;

namespace {

void
write_picture(ID3D11Device *device, ID3D11DeviceContext *context, Target &target)
{
	D3D11_TEXTURE2D_DESC about = {};
	target.finished->GetDesc(&about);
	about.Usage = D3D11_USAGE_STAGING;
	about.BindFlags = 0;
	about.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
	static ComPtr<ID3D11Texture2D> copy;
	if (!copy)
		check(device->CreateTexture2D(&about, nullptr, &copy), "a copy");
	context->CopyResource(copy.Get(), target.finished.Get());
	D3D11_MAPPED_SUBRESOURCE mapped = {};
	check(context->Map(copy.Get(), 0, D3D11_MAP_READ, 0, &mapped), "Map");
	for (unsigned y = 0; y < target.height; y++)
		fwrite(static_cast<const char *>(mapped.pData) + size_t(y) * mapped.RowPitch, 4, target.width, stdout);
	context->Unmap(copy.Get(), 0);
}

//! What moves without a user.
const Animals &
alone(double time, const Surroundings &around)
{
	static Turtle turtle;
	static Animals animals;
	static std::vector<Heard> heard;
	for (auto &list : animals)
		list.clear();
	heard.clear();
	live(time, around, animals);
	turtle.update(time, {}, around, heard);
	turtle.draw(time, {}, around, animals);
	return animals;
}

void
shoot(ID3D11Device *device, ID3D11DeviceContext *context, Scene &scene, Target &target, double time, float yaw, float pitch, Vec eye, float angle = 0.95f)
{
	scene.move(context, time, alone(time, scene.surroundings()));
	target.begin(context);
	const Pose head = moved(eye) * turned_y(-yaw * kPi / 180) * turned_x(pitch * kPi / 180);
	scene.draw(context, perspective(angle, float(target.width) / float(target.height), 0.08f, 220) * inverse(head), eye);
	target.finish(context);
	write_picture(device, context, target);
}

//! Drawn four times as wide and high, for clean edges.
void
logo(ID3D11Device *device, ID3D11DeviceContext *context, Scene &scene, double time, unsigned width, unsigned height, float yaw, float pitch, Vec eye,
     float angle, const Scene::Wires &wires)
{
	constexpr unsigned kTimes = 4;
	Target target(device, width * kTimes, height * kTimes);
	scene.move(context, time, alone(time, scene.surroundings()));
	target.begin(context);
	const Pose head = moved(eye) * turned_y(-yaw * kPi / 180) * turned_x(pitch * kPi / 180);
	const Projection view = perspective(angle * kPi / 180, float(width) / float(height), 0.05f, 220) * inverse(head);
	scene.draw(context, view, eye);
	scene.draw_wires(context, view, eye, {wires.from, wires.to, wires.strength, wires.width * kTimes});
	target.finish(context);
	D3D11_TEXTURE2D_DESC about = {};
	target.finished->GetDesc(&about);
	about.Usage = D3D11_USAGE_STAGING;
	about.BindFlags = 0;
	about.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
	ComPtr<ID3D11Texture2D> copy;
	check(device->CreateTexture2D(&about, nullptr, &copy), "a copy");
	context->CopyResource(copy.Get(), target.finished.Get());
	D3D11_MAPPED_SUBRESOURCE mapped = {};
	check(context->Map(copy.Get(), 0, D3D11_MAP_READ, 0, &mapped), "Map");
	float linear[256];
	for (int i = 0; i < 256; i++)
		linear[i] = i <= 10 ? float(i) / 255 / 12.92f : std::pow((float(i) / 255 + 0.055f) / 1.055f, 2.4f);
	std::vector<unsigned char> row(size_t(width) * 4);
	for (unsigned y = 0; y < height; y++) {
		for (unsigned x = 0; x < width; x++) {
			for (unsigned c = 0; c < 3; c++) {
				float sum = 0;
				for (unsigned j = 0; j < kTimes; j++)
					for (unsigned i = 0; i < kTimes; i++)
						sum += linear[static_cast<const unsigned char *>(mapped.pData)[size_t(y * kTimes + j) * mapped.RowPitch + (x * kTimes + i) * 4 + c]];
				const float v = sum / (kTimes * kTimes);
				row[x * 4 + c] = (unsigned char)(255 * (v <= 0.0031308f ? 12.92f * v : 1.055f * std::pow(v, 1 / 2.4f) - 0.055f) + 0.5f);
			}
			row[x * 4 + 3] = 255;
		}
		fwrite(row.data(), 1, row.size(), stdout);
	}
	context->Unmap(copy.Get(), 0);
}

void
speed(ID3D11Device *device, ID3D11DeviceContext *context, Scene &scene, unsigned width, unsigned height, double degrees, double rate)
{
	Target left(device, width, height), right(device, width, height);
	D3D11_QUERY_DESC disjoint_about = {D3D11_QUERY_TIMESTAMP_DISJOINT, 0}, stamp_about = {D3D11_QUERY_TIMESTAMP, 0};
	ComPtr<ID3D11Query> disjoint, start, end;
	check(device->CreateQuery(&disjoint_about, &disjoint), "a query");
	check(device->CreateQuery(&stamp_about, &start), "a query");
	check(device->CreateQuery(&stamp_about, &end), "a query");
	ComPtr<IDXGIDevice> dxgi;
	ComPtr<IDXGIAdapter> adapter;
	DXGI_ADAPTER_DESC card = {};
	check(device->QueryInterface(IID_PPV_ARGS(&dxgi)), "DXGI");
	check(dxgi->GetAdapter(&adapter), "DXGI");
	check(adapter->GetDesc(&card), "DXGI");
	printf("%ls, 2 x %u x %u, %.0f degrees a second, %.0f pictures a second\n", card.Description, width, height, degrees, rate);
	struct Took
	{
		double graphics, processor;
		int picture;
	};
	std::vector<Took> all;
	double around[12] = {};
	const auto began = std::chrono::steady_clock::now();
	for (int i = 0; i < 1600; i++) {
		if (rate > 0)
			while (std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count() < i / rate)
				YieldProcessor();
		const double time = i / 80.0;
		// Turns all the way round, a little up and down meanwhile.
		const float yaw = float(time * degrees), pitch = -10 + 25 * std::sin(float(time) * 0.7f);
		const auto before = std::chrono::steady_clock::now();
		context->Begin(disjoint.Get());
		context->End(start.Get());
		scene.move(context, time, alone(time, scene.surroundings()));
		for (Target *target : {&left, &right}) {
			const Pose head =
			    moved({0, 1.7f, 0}) * turned_y(-yaw * kPi / 180) * turned_x(pitch * kPi / 180) * moved({target == &left ? -0.032f : 0.032f, 0, 0});
			target->begin(context);
			scene.draw(context, perspective(1.75f, float(width) / float(height), 0.08f, 220) * inverse(head), head.place());
			target->finish(context);
		}
		context->End(end.Get());
		context->End(disjoint.Get());
		context->Flush();
		const double processor = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - before).count();
		D3D11_QUERY_DATA_TIMESTAMP_DISJOINT clock = {};
		UINT64 a = 0, b = 0;
		while (context->GetData(disjoint.Get(), &clock, sizeof(clock), 0) == S_FALSE || context->GetData(start.Get(), &a, sizeof(a), 0) == S_FALSE ||
		       context->GetData(end.Get(), &b, sizeof(b), 0) == S_FALSE) {
		}
		if (clock.Disjoint)
			continue;
		all.push_back({double(b - a) * 1000 / double(clock.Frequency), processor, i});
		double &most = around[int(std::fmod(yaw, 360.f) / 30)];
		if (i >= 10)
			most = std::max(most, all.back().graphics);
	}
	if (all.empty())
		return;
	for (auto part : {&Took::graphics, &Took::processor}) {
		std::sort(all.begin(), all.end(), [&](const Took &x, const Took &y) { return x.*part < y.*part; });
		printf("%s: middle %.2f ms, 99 of 100 below %.2f ms, longest", part == &Took::graphics ? "graphics card" : "processor", all[all.size() / 2].*part,
		       all[all.size() * 99 / 100].*part);
		for (size_t i = 1; i <= 5 && i <= all.size(); i++)
			printf(" %.2f (picture %d)", all[all.size() - i].*part, all[all.size() - i].picture);
		printf("\n");
	}
	printf("longest on the graphics card by direction, every 30 degrees to the right:");
	for (double most : around)
		printf(" %.2f", most);
	printf("\n");
}

//! Somebody with a headset and one controller, who does @p what.
void
act(ID3D11Device *device, ID3D11DeviceContext *context, Scene &scene, Target &target, const std::string &what, double seconds)
{
	const Surroundings &around = scene.surroundings();
	Walk walk(around);
	Turtle turtle;
	Animals animals;
	std::vector<Heard> heard;
	Hand gloves[2];
	for (int i = 0; i < int(seconds * 30); i++) {
		const double t = i / 30.0;
		const TurtleState there = turtle.state(around);
		Vec eye{0, 1.65f, 0}, look{0, -0.1f, -1};
		Visitor visitor;
		Input in;
		if (what == "pet") {
			const Vec side = normalized(cross(there.ahead, {0, 1, 0}));
			eye = there.place + side * 0.85f + there.ahead * 0.75f + Vec{0, 0.95f, 0};
			const Vec shell = there.place + Vec{0, 0.36f, 0};
			look = shell + there.ahead * 0.15f - eye;
			visitor.head = eye;
			if (t > 2)
				visitor.hands[1] = shell + there.ahead * (0.16f * float(std::sin(t * 5)));
		} else {
			look = {float(std::sin(0.9 * smooth(1, 6, float(t)))), -0.18f, -float(std::cos(0.9 * smooth(1, 6, float(t))))};
			in.head = facing(eye, look);
			in.hands[1] = facing(eye + Vec{0.2f, -0.4f, -0.3f}, {look.x, 0.20f * float(std::sin(t * 0.7)) + 0.25f, look.z});
			in.forward[1] = what == "walk" && std::fmod(t, 5) > 1 && std::fmod(t, 5) < 4 ? 1.f : 0.f;
			walk.update(in, 1 / 30.f, around, there.place);
			visitor.head = (walk.pose() * *in.head).place();
			eye = *visitor.head;
		}
		if (what == "hands")
			look = {0, -0.65f, -1};
		for (auto &list : animals)
			list.clear();
		heard.clear();
		live(t, around, animals);
		turtle.update(t, visitor, around, heard);
		turtle.draw(t, visitor, around, animals);
		walk.draw(t, animals);
		Grasp grasp;
		grasp.index = true;
		if (what == "hands") { // Open, trigger touched, trigger, grip, thumb, everything.
			const int part = int(t) % 6;
			grasp.index = part == 1 || part == 2 || part == 5;
			grasp.trigger = part == 2 || part == 5 ? 1.f : 0.f, grasp.grip = part == 3 || part == 5 ? 1.f : 0.f, grasp.thumb = part >= 4;
			for (int k = 0; k < 2; k++) {
				const float side = k ? 1.f : -1.f;
				// First the back of the right hand and the palm of the left one, then as somebody sees who points ahead.
				Pose model = moved(eye + Vec{side * 0.13f, -0.22f, -0.40f}) * turned_y(side * 0.25f) * turned_x(0.60f);
				if (t < 6)
					model = moved(eye + Vec{side * 0.09f, -0.18f, -0.26f}) * turned_x(-0.3f) * turned_z(side * -0.15f) *
					        turned_y(-kPi / 2) * turned_x(kPi / 2) * inverse(palm_of(k));
				gloves[k].update(model, grasp, t, 1 / 30.);
				gloves[k].update(model * moved({0.2f, 0, 0}), grasp, t, 0);
				gloves[k].draw(model, k, animals);
			}
		} else if (visitor.hands[1]) {
			// The palm down on the shell, fingers across.
			const Pose hand = facing(*visitor.hands[1] + Vec{0, 0.03f, 0}, there.place - eye - Vec{0, -0.6f, 0}, {1, 0, 0});
			const Pose flat = hand * inverse(palm_of(1));
			gloves[1].update(flat, grasp, t, 1 / 30.);
			gloves[1].update(flat * moved({0.2f, 0, 0}), grasp, t, 0);
			gloves[1].draw(flat, 1, animals);
		}
		scene.move(context, t, animals, walk.brightness());
		target.begin(context);
		scene.draw(context, perspective(1.0f, float(target.width) / float(target.height), 0.08f, 220) * inverse(facing(eye, look)), eye);
		target.finish(context);
		write_picture(device, context, target);
	}
}

void
sound(const Surroundings &around, double seconds, int kind)
{
	Soundscape sounds(around);
	std::vector<float> out(480 * 2);
	std::vector<Heard> heard;
	const auto start = std::chrono::steady_clock::now();
	for (int i = 0; i < int(seconds * 100); i++) {
		heard.clear();
		if (kind < 0)
			listen(i / 100.0, (i + 1) / 100.0, around, heard);
		else if (i % 250 == 0)
			heard.push_back({Noise(kind), {0.5f, 1, -1}, 1, uint32_t(i / 250)});
		for (const Heard &one : heard)
			sounds.play(one);
		sounds.render(out.data(), 480, moved({0, 1.7f, 0}), 1);
		fwrite(out.data(), 8, 480, stdout);
	}
	fprintf(stderr, "%.3f %% of one processor core\n",
	        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() / seconds * 100);
}

} // namespace

int
main(int argc, char **argv)
{
	const std::string what = argc > 2 ? argv[1] : "";
	auto number = [&](int i, double otherwise = 0) { return argc > i ? atof(argv[i]) : otherwise; };
	try {
		check(CoInitializeEx(nullptr, COINIT_MULTITHREADED), "COM");
		ComPtr<ID3D11Device> device;
		ComPtr<ID3D11DeviceContext> context;
		// For speed, the card can be chosen by its number.
		ComPtr<IDXGIAdapter> card;
		ComPtr<IDXGIFactory1> factory;
		if (what == "speed" && argc > 7) {
			check(CreateDXGIFactory1(IID_PPV_ARGS(&factory)), "DXGI");
			check(factory->EnumAdapters(UINT(number(7)), &card), "that graphics card");
		}
		check(D3D11CreateDevice(card.Get(), card ? D3D_DRIVER_TYPE_UNKNOWN : D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, nullptr, 0, D3D11_SDK_VERSION, &device, nullptr, &context), "Direct3D");
		if (what.empty())
			throw std::runtime_error("say film, picture or speed");
		Scene scene(device.Get(), argv[2]);
		if (what == "speed") {
			speed(device.Get(), context.Get(), scene, unsigned(number(3, 1648)), unsigned(number(4, 1776)), number(5, 120), number(6, 80));
			return 0;
		}
		_setmode(_fileno(stdout), _O_BINARY);
		if (what == "logo") {
			logo(device.Get(), context.Get(), scene, number(3), unsigned(number(4, 1280)), unsigned(number(5, 720)), float(number(6)), float(number(7)),
			     {float(number(8)), float(number(9, 1.7)), float(number(10))}, float(number(11, 55)),
			     {float(number(12, 3)), float(number(13, 10)), float(number(14, 0.8)), float(number(15, 1.2))});
			return 0;
		}
		if (what == "sound") {
			sound(scene.surroundings(), number(3, 30), int(number(4, -1)));
			return 0;
		}
		Target target(device.Get(), unsigned(number(4, 1280)), unsigned(number(5, 720)));
		if (what == "picture") {
			shoot(device.Get(), context.Get(), scene, target, number(3), float(number(6)), float(number(7)),
			      {float(number(8)), float(number(9, 1.7)), float(number(10))});
			return 0;
		}
		const double seconds = number(3, 20);
		if (what == "pet" || what == "walk" || what == "hands") {
			act(device.Get(), context.Get(), scene, target, what, seconds);
			return 0;
		}
		if (what == "sky") {
			for (int i = 0; i < int(seconds * 30); i++)
				shoot(device.Get(), context.Get(), scene, target, i / 30.0, 0, 16, {0, 1.7f, 0}, 1.2f);
			return 0;
		}
		for (int i = 0; i < int(seconds * 30); i++) {
			// Looks around slowly, the way a person would, and at the turtle first.
			const double t = i / 30.0, u = t / seconds;
			const Vec to = turtle_at(t, scene.surroundings()).place;
			const float turtle_yaw = std::atan2(to.x, -to.z) * 180 / kPi, turtle_pitch = -std::atan2(1.7f - to.y, std::hypot(to.x, to.z)) * 180 / kPi;
			const float leave = smooth(0.22f, 0.36f, float(u));
			const float yaw = turtle_yaw * (1 - leave) + leave * (float(20 - 75 * smooth(0.40f, 0.95f, float(u))));
			const float pitch = (turtle_pitch + 9) * (1 - leave) + leave * float(1 + 7 * smooth(0.55f, 0.8f, float(u)));
			shoot(device.Get(), context.Get(), scene, target, t, yaw, pitch, {0, 1.7f, 0}, 1.0f);
		}
	} catch (const std::exception &problem) {
		fprintf(stderr, "%s\n", problem.what());
		return 1;
	}
	return 0;
}
