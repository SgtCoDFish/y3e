// Simple sound queue for synchronous sound handling in SDL

// Copyright (C) 2005 Shay Green. MIT license.

#ifndef SOUND_QUEUE_H
#define SOUND_QUEUE_H

#include <SDL2/SDL.h>

// A bounded interleaved S16 queue. The SDL callback and producer are
// synchronized with SDL_LockAudio(), so the callback never sees a partially
// written sample buffer.
class Sound_Queue {
public:
	Sound_Queue();
	~Sound_Queue();

	// Initialize with specified sample rate and channel count.
	// Returns NULL on success, otherwise error string.
	const char* start(long sample_rate, int chan_count = 1);

	// Number of interleaved samples waiting to be played.
	int sample_count() const;

	// Write interleaved samples. If the bounded queue is full, discard the
	// oldest samples rather than blocking emulation indefinitely.
	typedef short sample_t;
	void write(const sample_t*, int count);

	// Remove queued samples (used when changing ROMs or resetting audio).
	void clear();

	sample_t const* currently_playing() const { return currently_playing_; }

	// Stop audio output.
	void stop();

private:
	enum { buf_size = 4096, buf_count = 4, callback_frames = 1024 };
	sample_t* bufs;
	sample_t* currently_playing_;
	int capacity_;
	int read_pos_;
	int write_pos_;
	int queued_;
	bool sound_open;

	void fill_buffer(Uint8*, int);
	static void fill_buffer_(void*, Uint8*, int);
};

#endif
