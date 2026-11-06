/*
 * Copyright (c) 2015, 2016 See AUTHORS file.
 * All rights reserved.

 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *    * Redistributions of source code must retain the above copyright
 *      notice, this list of conditions and the following disclaimer.
 *    * Redistributions in binary form must reproduce the above copyright
 *      notice, this list of conditions and the following disclaimer in the
 *      documentation and/or other materials provided with the distribution.
 *    * Neither the name of the <organization> nor the
 *      names of its contributors may be used to endorse or promote products
 *      derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL <COPYRIGHT HOLDER> BE LIABLE FOR ANY
 * DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
 * ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include <algorithm>
#include <iostream>

#include "Emulator.hpp"
#include "SDLAudioHandler.hpp"
#include "Y3EPlatformOptions.hpp"

namespace y3e {

SDLAudioHandler::SDLAudioHandler(Emulator * emulator_) :
		        AudioHandler(emulator_) {
	audioDebug();

//	apu.treble_eq(-20.0);
//	stereoBuffer.bass_freq(461);
//	apu.volume(0.5);

	apu.output(stereoBuffer.center(), stereoBuffer.left(), stereoBuffer.right());
	stereoBuffer.clock_rate(kCpuClockHz);

	if (stereoBuffer.set_sample_rate(kSampleRate) != nullptr) {
		std::cout << "Couldn't set sample rate.\n";
		error_ = true;
		return;
	}

	const char* queueError = queue.start(kSampleRate, kChannels);
	if (queueError != nullptr) {
		std::cout << "Couldn't start audio queue: " << queueError << "\n";
		error_ = true;
		return;
	}
}

void SDLAudioHandler::update(const int64_t &clocks) {
	// Emulator instruction clocks are CPU clocks. Gb_Apu register timestamps
	// and end_frame() lengths must use precisely this same unit.
	frameClocks += static_cast<gb_time_t>(clocks);
	while (frameClocks >= kApuFrameClocks) {
		endApuFrame(kApuFrameClocks);
		frameClocks -= kApuFrameClocks;
	}
}

void SDLAudioHandler::endFrame() {
	// This is only for an explicit lifecycle/frame flush. Normal operation
	// always ends fixed 70,224-clock APU frames in update().
	if (frameClocks != 0) {
		endApuFrame(frameClocks);
		frameClocks = 0;
	}
}

void SDLAudioHandler::reset() {
	apu.reset();
	stereoBuffer.clear();
	frameClocks = 0;
	queue.clear();
}

void SDLAudioHandler::endApuFrame(gb_time_t clocks) {
	const bool isStereo = apu.end_frame(clocks);
	stereoBuffer.end_frame(clocks, isStereo);
	play();
}

void SDLAudioHandler::play() {
	// read_samples() and samples_avail() are interleaved sample quantities.
	// Drain a final partial chunk too, so it does not wait for another frame.
	while (stereoBuffer.samples_avail() > 0) {
		const long available = stereoBuffer.samples_avail();
		const long requested = std::min<long>(available, buffer.size());
		const long samplesRead = stereoBuffer.read_samples(buffer.data(), requested);
		if (samplesRead <= 0) {
			break;
		}
		queue.write(buffer.data(), static_cast<int>(samplesRead));
	}
	hasAudio_ = false;
}

bool SDLAudioHandler::handleAudioRegisterRead(const uint16_t &address, uint8_t &val) {
	val = apu.read_register(frameClocks, address);

	return true;
}

void SDLAudioHandler::audioDebug() {
	std::cout << "Audio debug info:\n";

	const char * const driverName = SDL_GetCurrentAudioDriver();

	if (driverName == nullptr) {
		std::cout << "\tNo audio driver loaded." << "\n";
	} else {
		std::cout << "\tCurrent audio driver: " << driverName << "\n";
	}

	std::cout << "\tAudio drain size: " << kInterleavedSamplesPerDrain
	          << " interleaved samples" << std::endl;
}

void SDLAudioHandler::internalAudioRegisterHandler(const uint16_t &address, const uint8_t &value) {
	apu.write_register(frameClocks, address, value);
}

void SDLAudioHandler::setVolume(double newVol) {
	apu.volume(newVol);
}

}

