// Gb_Snd_Emu 0.1.4. http://www.slack.net/~ant/

#include <algorithm>
#include <cassert>
#include <cstring>

#include "Sound_Queue.h"

/*
 * Portions of this file are derived from Gb_Snd_Emu 0.1.4 and retain the
 * following MIT license notice. The notice applies to those portions, not to
 * the file as a whole.
 *
 * Copyright (C) 2005 Shay Green. Permission is hereby granted, free of
 * charge, to any person obtaining a copy of this software module and associated
 * documentation files (the "Software"), to deal in the Software without
 * restriction, including without limitation the rights to use, copy, modify,
 * merge, publish, distribute, sublicense, and/or sell copies of the Software,
 * and to permit persons to whom the Software is furnished to do so, subject to
 * the following conditions: The above copyright notice and this permission
 * notice shall be included in all copies or substantial portions of the
 * Software. THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN
 * NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
 * DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR
 * OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE
 * USE OR OTHER DEALINGS IN THE SOFTWARE.
 */

static const char* sdl_error(const char* str) {
	const char* sdl_str = SDL_GetError();
	return (sdl_str && *sdl_str) ? sdl_str : str;
}

Sound_Queue::Sound_Queue() :
	bufs(nullptr), currently_playing_(nullptr), capacity_(0), read_pos_(0),
	write_pos_(0), queued_(0), sound_open(false) {
}

Sound_Queue::~Sound_Queue() {
	stop();
}

const char* Sound_Queue::start(long sample_rate, int chan_count) {
	assert(!bufs);
	if (chan_count <= 0) {
		return "Invalid channel count";
	}

	capacity_ = buf_size * buf_count;
	bufs = new sample_t[capacity_];
	if (!bufs) {
		return "Out of memory";
	}
	currently_playing_ = bufs;
	read_pos_ = write_pos_ = queued_ = 0;

	SDL_AudioSpec desired{};
	desired.freq = sample_rate;
	desired.format = AUDIO_S16SYS;
	desired.channels = static_cast<Uint8>(chan_count);
	desired.samples = callback_frames;
	desired.callback = fill_buffer_;
	desired.userdata = this;

	SDL_AudioSpec obtained{};
	if (SDL_OpenAudio(&desired, &obtained) < 0) {
		const char* error = sdl_error("Couldn't open SDL audio");
		delete[] bufs;
		bufs = nullptr;
		return error;
	}

	// Audio is fed as native signed 16-bit interleaved stereo. Do not silently
	// reinterpret a converted format or a different rate.
	if (obtained.freq != sample_rate || obtained.format != AUDIO_S16SYS ||
		obtained.channels != chan_count) {
		SDL_CloseAudio();
		delete[] bufs;
		bufs = nullptr;
		return "SDL audio device does not support requested S16 format/rate/channels";
	}

	sound_open = true;
	SDL_PauseAudio(0);
	return nullptr;
}

void Sound_Queue::stop() {
	if (sound_open) {
		sound_open = false;
		SDL_PauseAudio(1);
		SDL_CloseAudio();
	}
	delete[] bufs;
	bufs = nullptr;
	currently_playing_ = nullptr;
	capacity_ = read_pos_ = write_pos_ = queued_ = 0;
}

int Sound_Queue::sample_count() const {
	if (!sound_open) {
		return 0;
	}
	SDL_LockAudio();
	const int count = queued_;
	SDL_UnlockAudio();
	return count;
}

void Sound_Queue::clear() {
	if (!sound_open) {
		return;
	}
	SDL_LockAudio();
	read_pos_ = write_pos_ = queued_ = 0;
	SDL_UnlockAudio();
}

void Sound_Queue::write(const sample_t* in, int count) {
	if (!sound_open || !in || count <= 0) {
		return;
	}

	SDL_LockAudio();
	// Keep the newest audio if a producer gets ahead of the callback.
	if (count > capacity_) {
		in += count - capacity_;
		count = capacity_;
	}
	while (queued_ + count > capacity_) {
		read_pos_ = (read_pos_ + 1) % capacity_;
		--queued_;
	}
	for (int i = 0; i < count; ++i) {
		bufs[write_pos_] = in[i];
		write_pos_ = (write_pos_ + 1) % capacity_;
	}
	queued_ += count;
	SDL_UnlockAudio();
}

void Sound_Queue::fill_buffer(Uint8* out, int byte_count) {
	// This function runs with SDL's audio lock already held.
	const int requested_samples = byte_count / static_cast<int>(sizeof(sample_t));
	const int samples_to_copy = std::min(requested_samples, queued_);
	currently_playing_ = bufs ? bufs + read_pos_ : nullptr;
	for (int i = 0; i < samples_to_copy; ++i) {
		reinterpret_cast<sample_t*>(out)[i] = bufs[read_pos_];
		read_pos_ = (read_pos_ + 1) % capacity_;
	}
	queued_ -= samples_to_copy;
	std::memset(out + samples_to_copy * sizeof(sample_t), 0,
		static_cast<size_t>(byte_count - samples_to_copy * sizeof(sample_t)));
}

void Sound_Queue::fill_buffer_(void* user_data, Uint8* out, int count) {
	static_cast<Sound_Queue*>(user_data)->fill_buffer(out, count);
}
