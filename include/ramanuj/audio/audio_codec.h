#ifndef RAMANUJ_AUDIO_CODEC_H
#define RAMANUJ_AUDIO_CODEC_H

#include "audio.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Production Audio Decoders & Pull-Based Streaming Readers (B4).
 *
 * Formats:
 *  - WAV  (pure C11, 8/16/24/32-bit PCM & 32-bit IEEE float, mono/stereo).
 *  - FLAC (pure C11 RFC 9639 subset decoder, 8..32-bit mono/stereo, CONSTANT/
 *          VERBATIM/FIXED/LPC up to order 32, RICE/RICE2, L/R/M/S stereo,
 *          strict CRC-8 header + CRC-16 frame integrity checks).
 *  - OGG Vorbis (dynamic runtime load of libvorbisfile.so.3 via rmj_dynlib;
 *          returns RMJ_ERR_CAPABILITY_MISSING if unavailable at runtime).
 *
 * Guarantees:
 *  - Zero OS/external headers in public API.
 *  - Zero bare malloc/free (all buffers use caller/default rmj_allocator with
 *    RMJ_ALLOC_ASSET / RMJ_MEM_AUDIO or RMJ_ALLOC_PERSISTENT / RMJ_MEM_AUDIO).
 *  - Overflow-safe bounds checks rejecting malformed/truncated/corrupt streams.
 */

#define RMJ_AUDIO_MAX_DECODE_FRAMES (64U * 1024U * 1024U) /* ~512 MiB stereo f32 cap */

typedef enum rmj_audio_format {
    RMJ_AUDIO_FMT_UNKNOWN = 0,
    RMJ_AUDIO_FMT_WAV     = 1,
    RMJ_AUDIO_FMT_FLAC    = 2,
    RMJ_AUDIO_FMT_OGG     = 3
} rmj_audio_format;

typedef struct rmj_audio_stream_reader rmj_audio_stream_reader;

RMJ_API rmj_audio_format rmj_audio_probe_format(const rmj_u8* bytes, rmj_usize size);
RMJ_API bool             rmj_audio_codec_available(rmj_audio_format fmt);

/* Decode entire FLAC asset into caller-owned f32 interleaved buffer (RMJ_ALLOC_ASSET / RMJ_MEM_AUDIO). */
RMJ_API rmj_result rmj_audio_decode_flac(const rmj_allocator* alloc,
                                         const rmj_u8* bytes,
                                         rmj_usize size,
                                         rmj_f32** out_pcm_interleaved,
                                         rmj_u32* out_frame_count,
                                         rmj_u32* out_sample_rate,
                                         rmj_u32* out_channels);

/* Decode entire OGG Vorbis asset into caller-owned f32 interleaved buffer (RMJ_ALLOC_ASSET / RMJ_MEM_AUDIO). */
RMJ_API rmj_result rmj_audio_decode_ogg(const rmj_allocator* alloc,
                                        const rmj_u8* bytes,
                                        rmj_usize size,
                                        rmj_f32** out_pcm_interleaved,
                                        rmj_u32* out_frame_count,
                                        rmj_u32* out_sample_rate,
                                        rmj_u32* out_channels);

/* Auto-detect format (WAV / FLAC / OGG) and decode entire asset. */
RMJ_API rmj_result rmj_audio_decode_memory(const rmj_allocator* alloc,
                                           const rmj_u8* bytes,
                                           rmj_usize size,
                                           rmj_f32** out_pcm_interleaved,
                                           rmj_u32* out_frame_count,
                                           rmj_u32* out_sample_rate,
                                           rmj_u32* out_channels,
                                           rmj_audio_format* out_format);

/*
 * Pull-based streaming reader (decodes one FLAC frame / WAV chunk / OGG chunk at a time
 * without decompressing the entire asset into RAM).
 *  - open_memory: caller must keep [bytes, bytes+size) valid until close().
 *  - open_file:   streams directly from disk; zero full-file RAM buffer.
 *  - close:       destroys the engine stream clip (fails with RMJ_ERR_INVALID_STATE
 *                 while a voice is still playing it) and frees reader state.
 */
RMJ_API rmj_result rmj_audio_stream_open_memory(rmj_audio_engine* eng,
                                                const rmj_allocator* alloc,
                                                const rmj_u8* bytes,
                                                rmj_usize size,
                                                rmj_audio_stream_reader** out_reader,
                                                rmj_audio_clip_h* out_clip);

RMJ_API rmj_result rmj_audio_stream_open_file(rmj_audio_engine* eng,
                                              const rmj_allocator* alloc,
                                              const char* filepath,
                                              rmj_audio_stream_reader** out_reader,
                                              rmj_audio_clip_h* out_clip);

RMJ_API rmj_result rmj_audio_stream_close(rmj_audio_engine* eng,
                                          rmj_audio_stream_reader* reader);

RMJ_API rmj_audio_format rmj_audio_stream_get_format(const rmj_audio_stream_reader* reader);
RMJ_API rmj_u32          rmj_audio_stream_get_sample_rate(const rmj_audio_stream_reader* reader);
RMJ_API rmj_u32          rmj_audio_stream_get_channels(const rmj_audio_stream_reader* reader);

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_AUDIO_CODEC_H */
