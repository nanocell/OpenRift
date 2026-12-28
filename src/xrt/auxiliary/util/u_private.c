// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Leaves out of a log what would identify somebody's devices or the person, since logs get posted publicly.
 * @ingroup aux_util
 */

#include "u_private.h"

#include <ctype.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#define MOST_VALUES 8
#define MOST_IDS 16
#define ID_DIGITS 16
//! Some of our lines leave out the zeros in front.
#define LEAST_ID_DIGITS 13
//! Ids that were cut off. Shorter ones say nothing about the device.
#define CUT_ID_DIGITS 5

static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
static struct
{
	char value[64], name[32];
} values[MOST_VALUES];
static size_t value_count;
static char ids[MOST_IDS][ID_DIGITS + 1];
static size_t id_count;

struct writer
{
	char text[4096];
	size_t length;
};

static void
write_text(struct writer *w, const char *text, size_t length)
{
	const size_t room = sizeof(w->text) - 1 - w->length;
	if (length > room) {
		length = room;
	}
	memcpy(w->text + w->length, text, length);
	w->length += length;
}

static void
write_name(struct writer *w, const char *name)
{
	write_text(w, name, strlen(name));
}

//! Whether the text starts with this, in any case.
static bool
starts_with(const char *text, const char *with)
{
	for (; *with != '\0'; text++, with++) {
		if (tolower((unsigned char)*text) != tolower((unsigned char)*with)) {
			return false;
		}
	}
	return true;
}

static bool
follows(const char *start, const char *at, const char *word)
{
	const size_t length = strlen(word);
	return (size_t)(at - start) >= length && starts_with(at - length, word);
}

static bool
follows_any(const char *start, const char *at, const char *const words[], size_t count)
{
	for (size_t i = 0; i < count; i++) {
		if (follows(start, at, words[i])) {
			return true;
		}
	}
	return false;
}

static void
write_id(struct writer *w, const char *digits, size_t count)
{
	char id[ID_DIGITS + 1], name[32];
	memset(id, '0', ID_DIGITS);
	for (size_t i = 0; i < count; i++) {
		id[ID_DIGITS - count + i] = (char)tolower((unsigned char)digits[i]);
	}
	id[ID_DIGITS] = '\0';
	size_t which = 0;
	while (which < id_count && strcmp(ids[which], id) != 0) {
		which++;
	}
	if (which == id_count && id_count < MOST_IDS) {
		memcpy(ids[id_count++], id, sizeof(id));
	}
	if (which < id_count) {
		snprintf(name, sizeof(name), "<id %u>", (unsigned)which + 1);
	} else {
		snprintf(name, sizeof(name), "<id>");
	}
	write_name(w, name);
}

void
u_private_add(const char *value, const char *name)
{
	const size_t length = value != NULL ? strlen(value) : 0;
	if (length < 5 || length >= sizeof(values[0].value)) {
		return;
	}
	pthread_mutex_lock(&mutex);
	bool known = false;
	for (size_t i = 0; i < value_count; i++) {
		known = known || strcmp(values[i].value, value) == 0;
	}
	if (!known && value_count < MOST_VALUES) {
		snprintf(values[value_count].value, sizeof(values[0].value), "%s", value);
		snprintf(values[value_count].name, sizeof(values[0].name), "%s", name);
		value_count++;
	}
	pthread_mutex_unlock(&mutex);
}

void
u_private_mask(char *text, size_t size)
{
	static const char *const homes[] = {"\\users\\", "/users/", "\\\\users\\\\", "/home/"};
	static const char *const addresses[] = {"wireless address: ", "wireless address: 0x"};
	static const char *const devices[] = {"device ", "connected ", "controller: ", "device 0x", "connected 0x", "controller: 0x"};
	// These lines can be cut anywhere, with the next one right behind.
	const bool about_radio = strstr(text, "{WIHO}") != NULL || strstr(text, "{PUWL}") != NULL;

	struct writer w;
	w.length = 0;
	pthread_mutex_lock(&mutex);
	const char *at = text;
	while (*at != '\0') {
		bool done = false;
		for (size_t i = 0; i < value_count && !done; i++) {
			if (starts_with(at, values[i].value)) {
				write_name(&w, values[i].name);
				at += strlen(values[i].value);
				done = true;
			}
		}
		if (done) {
			continue;
		}
		if (follows_any(text, at, homes, sizeof(homes) / sizeof(homes[0]))) {
			const size_t name = strcspn(at, "\\/\"\r\n:<>|");
			if (name > 0) {
				write_name(&w, "<user>");
				at += name;
				continue;
			}
		}
		const bool first_digit = isxdigit((unsigned char)*at) && (at == text || !isxdigit((unsigned char)at[-1]));
		if (first_digit) {
			size_t digits = 0;
			bool letter = false;
			while (isxdigit((unsigned char)at[digits])) {
				letter = letter || isalpha((unsigned char)at[digits]);
				digits++;
			}
			// A number of that length without a letter is a time, unless it is written as hex.
			if (digits >= LEAST_ID_DIGITS && digits <= ID_DIGITS &&
			    (letter || (digits == ID_DIGITS && (follows(text, at, "0x") || about_radio)))) {
				write_id(&w, at, digits);
			} else if (follows_any(text, at, addresses, sizeof(addresses) / sizeof(addresses[0])) ||
			           (about_radio && digits >= CUT_ID_DIGITS &&
			            follows_any(text, at, devices, sizeof(devices) / sizeof(devices[0])))) {
				write_name(&w, "<id>");
			} else {
				write_text(&w, at, digits);
			}
			at += digits;
			continue;
		}
		write_text(&w, at++, 1);
	}
	pthread_mutex_unlock(&mutex);
	w.text[w.length] = '\0';
	snprintf(text, size, "%s", w.text);
}
