# Plan: Repair SDL Game Boy Audio

## Goal

Make the SDL frontend produce continuous, correctly paced Game Boy audio with valid channel layout and APU timing. Preserve the existing `Gb_Apu`/`Stereo_Buffer` implementation rather than attempting to maintain the incomplete hand-rolled channel emulation in `AudioHandler`.

## Investigation summary

### Sound path

1. `Emulator::doRun()` (`src/Emulator.cpp`) executes an instruction, obtains its CPU clock count, and calls `audio->update(clocks)` once per instruction.
2. Writes to `0xFF10`–`0xFF3F` are intercepted in `MemoryManager::write()` (`src/MemoryManager.cpp`) and forwarded to `AudioHandler::handleAudioRegisterWrite()`; `SDLAudioHandler::internalAudioRegisterHandler()` passes them to `Gb_Apu::write_register()`.
3. `SDLAudioHandler` (`SDL2/SDLAudioHandler.cpp`) supplies the APU output to `Stereo_Buffer`, ends periodic APU frames, reads interleaved samples from that buffer, and writes them to the legacy SDL callback queue (`GBSndEmu/Sound_Queue.*`).
4. The bundled `GBSndEmu/usage.txt` specifies the intended contract: register timestamps and `end_frame(length)` must both use CPU clocks relative to the current APU frame; the buffer clock rate is `4,194,304` Hz. `Stereo_Buffer` emits *interleaved stereo pairs*.

### Findings that can cause the reported audio failure

| Area | Evidence | Impact |
| --- | --- | --- |
| APU timestamps use the wrong unit | `SDLAudioHandler::update()` adds `clocks / 4` to `frameClocks`, and reads/writes use that value. The APU and its buffer are configured for the Game Boy CPU clock (`4,194,304`), while `endFrame()` compensates only at frame end with `SOUND_CLOCKS * ticksToTime`. | Register writes occur at one-quarter of their real timestamp while a frame lasts four times as long on non-Windows builds. This breaks waveform/envelope timing and leaves a discontinuity before every frame boundary. It is also platform-dependent due to `ticksToTime`. |
| Audio frame cadence is not the Game Boy cadence | `SOUND_CLOCKS` is `20,000`; at the current CPU clock this becomes 80,000 clocks (about 52.4 frames/second), whereas a Game Boy video frame is 70,224 clocks (about 59.7 Hz). | Incorrect timing and a nonstandard cadence make buffering and audio/video sync harder; it can contribute to crackles or underruns. |
| Stereo samples are opened as mono | `Stereo_Buffer::read_samples()` writes `[left, right]` pairs, but the handler starts `queue` with `queue.start(SAMPLE_RATE, 1)`. | SDL consumes alternating left/right sample values as consecutive mono samples instead of stereo frames, producing incorrect playback/pitch/channel handling. |
| Buffer units are confused | `BUFFER_SIZE` is derived as a scalar count, the `std::array<blip_sample_t, BUFFER_SIZE>` is allocated in samples, but `OUT_BUF_SIZE` divides it by `sizeof(blip_sample_t)` as if it were bytes. | The producer reads only half of the allocated sample array; sample/frame terminology is unclear and makes future fixes error-prone. Together with mono queue configuration, it prevents choosing a coherent SDL callback size and latency target. |
| Playback drains only whole threshold chunks | `play()` reads only while `samples_avail() >= OUT_BUF_SIZE`; leftover samples wait until a later APU frame. | Adds jitter/latency and can starve the callback at startup or under load. |
| Device format is assumed, not obtained | `Sound_Queue::start()` calls `SDL_OpenAudio(&as, NULL)`, then assumes the requested rate, format, channels, and callback byte count were granted. | Devices/backends permitted to negotiate a different format can play corrupted or wrongly paced audio. |
| The base audio register model is incomplete and contains mistakes | `AudioHandler.cpp` leaves NR50/NR51 unimplemented, has an inverted-looking NR30 assignment (`channel3.on = (onOffToggle != 1)` despite bit 7 being `0x80`), and interprets envelope direction opposite to the documented Game Boy meaning. | This does not currently synthesize SDL output because the SDL subclass delegates to `Gb_Apu`, but it is misleading duplicate state and would be faulty if a backend relied on it. |
| Hardware register behavior is not fully represented in `MemoryManager` | `MemoryManager::read()` notes sound-register handling as TODO; memory writes retain most raw values while the APU owns its own state. | Games that depend on masked/read-only sound register bits or NR52 channel-status reads can observe inaccurate values unless `Gb_Apu::read_register()` is consistently the source of truth and verified. |
| No automated audio coverage exists | Repository search found no project tests; only upstream demos in `GBSndDemos/` exercise the library. | Timing, interleaving, and regressions cannot be detected without adding focused tests/harnesses. |

## Implementation plan

### 1. Establish the timing and output contract

- In `SDL2/SDLAudioHandler.hpp/.cpp`, replace the mixed machine-cycle/CPU-cycle scheme with explicit CPU-clock constants:
  - `kCpuClockHz = 4'194'304`;
  - `kApuFrameClocks = 70'224` (one Game Boy frame), or a clearly documented smaller CPU-clock chunk that divides this value exactly;
  - one fixed requested output rate, initially `44'100` Hz unless device negotiation requires the obtained rate.
- Keep `frameClocks` exclusively in CPU clocks. `update(clocks)` must add `clocks` without division; all `Gb_Apu::read_register()` and `write_register()` calls use that same counter; `apu.end_frame(frameClocks)` and `stereoBuffer.end_frame(frameClocks, stereo)` receive exactly that elapsed count before resetting the counter to zero.
- Remove `ticksToTime` and its Windows/Raspberry-Pi conditional behavior. Platform type must not change emulated APU time.
- Decide and document whether frames are ended at exactly 70,224 CPU clocks or at a smaller bounded chunk. If choosing chunks, carry the remainder and ensure register timestamps stay relative to the current chunk. Do not tie APU emulation to host FPS limiting or SDL callback timing.

### 2. Correct the SDL sample format and queue accounting

- Define all audio-buffer quantities by unit in `SDLAudioHandler` (for example: `kChannels = 2`, `kFramesPerCallback`, `kInterleavedSamplesPerCallback = kChannels * kFramesPerCallback`). Size `std::array<blip_sample_t, ...>` in interleaved samples and pass its full `.size()` to `Stereo_Buffer::read_samples()`.
- Start `Sound_Queue` with two channels. Confirm that its existing `buf_size` means interleaved `int16_t` samples and that `SDL_AudioSpec.samples` is correctly converted to frames per channel.
- Update `Sound_Queue::start()` to initialize `SDL_AudioSpec` with `{}` and request the desired stereo S16 format. Capture the obtained `SDL_AudioSpec` from `SDL_OpenAudio`; either support the obtained S16/stereo configuration explicitly or reject incompatible negotiation with a useful error rather than silently misinterpreting it.
- Make callback copy sizes safe: derive expected callback bytes from the obtained format/channels, copy only the available queued buffer data, and zero-fill any remainder. Preserve the no-allocation/no-I/O callback requirement.
- Rework queue fullness and producer/consumer synchronization so the callback never reads a buffer still being written. Avoid using `SDL_SemValue()` as a correctness decision across threads; use a mutex/atomic ring indices plus semaphores, or replace the wrapper with SDL’s queued-audio API if the project’s SDL2 minimum version supports it. Bound the queue to a small latency target and define the policy for overflow (block/throttle producer versus dropping old audio).
- In `play()`, drain all currently available complete interleaved samples, including a final partial chunk, into the queue. Retain incomplete stereo pairs for the next drain only if the buffer API can return an odd count (normally it should not).

### 3. Make register ownership and reset behavior coherent

- Treat `Gb_Apu` as the authoritative implementation for sound register reads, write side effects, channel status, routing, envelopes, wave RAM, and master enable. Continue forwarding all `0xFF10`–`0xFF3F` writes through `MemoryManager` to it.
- Verify with the APU API that reads of all relevant addresses, especially NR52 (`0xFF26`) and wave RAM, are returned by `SDLAudioHandler::handleAudioRegisterRead()`. Ensure raw `MemoryManager::memory` does not override APU-owned reads.
- Define a reset/load-ROM lifecycle for the SDL handler: reset `Gb_Apu`, clear `Stereo_Buffer`, reset the clock accumulator, and flush the host queue so prior-ROM audio cannot leak into a newly loaded ROM. Ensure audio-device failure cleanly falls back to the no-op handler without leaving an open SDL device.
- Either remove the duplicate decoded channel fields and register handlers from `AudioHandler` or clearly limit them to non-SDL bookkeeping. At minimum, fix the NR30/envelope-direction bugs and implement/remove the NR50/NR51 TODOs so a future backend cannot accidentally use incorrect state.

### 4. Add validation before and after the fix

- Add a small non-SDL unit/integration harness around `Gb_Apu`/`Stereo_Buffer` and `SDLAudioHandler` timing seams. Feed known register writes at known CPU clocks, end frames totaling 4,194,304 clocks, and assert that the generated stereo sample count is approximately `2 * sampleRate` interleaved samples and that timestamps never exceed the frame length.
- Add tests for channel/layout accounting: `Stereo_Buffer` output is read in even interleaved sample counts; a configured two-channel SDL spec converts callback frames to the correct byte count; partial queue buffers are zero-filled rather than copied out of bounds.
- Add register behavior tests using representative NR52, routing (NR51), master-volume (NR50), trigger, and wave-RAM writes. Compare the values returned by `MemoryManager::read()` with `Gb_Apu`’s documented behavior.
- Use the included `GBSndDemos/demo.cpp`/`demo_sdl.cpp` as a library sanity baseline, then run representative ROMs already listed in `README.md` (Tetris, Pokémon, Zelda, and a title with channel-3/noise effects). Test at normal speed, with FPS limiting disabled, after volume changes, after mute/unmute via NR52, and after audio-device initialization failure.
- During manual testing, log (debug-only) CPU clocks per APU frame, samples produced/queued/consumed, underruns, and queue high-water mark. Remove or gate logs after confirming stable behavior.

## Acceptance criteria

- APU register timestamps and `end_frame()` lengths are consistently expressed in CPU clocks, with no OS-specific timing multiplier.
- SDL is configured for (or explicitly validates) signed 16-bit stereo, and `Stereo_Buffer`’s interleaved output reaches the device as left/right pairs.
- One emulated second produces approximately the selected sample rate of stereo frames, independent of host FPS limiting and platform.
- Sustained gameplay has no periodic silence, stutter, half-speed playback, or channel alternation artifacts; the queue remains bounded without callback races or out-of-bounds copies.
- Automated timing/layout/register tests and a documented manual ROM test pass.
