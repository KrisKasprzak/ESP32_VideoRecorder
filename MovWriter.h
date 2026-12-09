/*
  MovWriter: writes Motion-JPEG video to a QuickTime .mov file on an SD card.

  The camera already delivers every frame as a JPEG, so no video encoding is needed: the JPEG
  frames are stored back to back, and an index (the "moov" atom) is written at the end when
  recording stops. Each frame keeps its real capture time, so the video plays back at the right
  speed even though the frame rate changes with the scene and the SD card speed.

  File layout:
    ftyp   file type "qt  "
    wide   (placeholder, standard in QuickTime files)
    mdat   the JPEG frames, one after another. The size is patched in at the end.
    moov   movie header + one video track: frame sizes (stsz), file offsets (stco), and
           durations (stts). Codec 'jpeg' = Photo-JPEG / Motion-JPEG.

  Plays in VLC, QuickTime Player, ffmpeg/ffplay, and most video editors.

  Notes:
  - The index is only written when recording stops. If the power is lost while recording, the
    file can't be played (the frames are still in it and can be recovered with tools such as
    "untrunc", but that's outside this sketch).
  - Files are limited to just under 4 GB (FAT32 limit, and 32-bit offsets).
  - Writes go through a staging buffer in internal, DMA-capable RAM. The SD driver can't DMA
    straight from PSRAM (where the camera frames are), and would otherwise write one 512-byte
    sector at a time, which is very slow.
*/
#pragma once

#include <Arduino.h>
#include <FS.h>
#include "esp_heap_caps.h"

class MovWriter {
public:
  // Reserve memory for the frame index (PSRAM) and the write buffer (internal RAM). Call once at
  // startup. Returns false if the memory isn't available.
  bool allocate(uint32_t maxFrames) {
    if (!_sizes) {
      // Try the requested size, then smaller, so a busy PSRAM still allows shorter videos
      for (uint32_t n = maxFrames; n >= 1000 && !_sizes; n /= 2) {
        _sizes = (uint32_t *)ps_malloc(n * sizeof(uint32_t));
        _times = (uint32_t *)ps_malloc(n * sizeof(uint32_t));
        if (_sizes && _times) {
          _maxFrames = n;
        } else {
          free(_sizes);
          free(_times);
          _sizes = _times = nullptr;
        }
      }
    }
    if (!_buf) {
      static const size_t tries[] = { 32768, 16384, 8192, 4096 };
      for (size_t t : tries) {
        _buf = (uint8_t *)heap_caps_malloc(t, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        if (_buf) {
          _bufCap = t;
          break;
        }
      }
    }
    return _sizes && _buf;
  }

  // Start a new video in an open, empty file (opened with FILE_WRITE). Every frame must be
  // width x height pixels.
  bool begin(File &file, uint16_t width, uint16_t height) {
    if (!_sizes || !_buf) return false;
    _file = &file;
    _width = width;
    _height = height;
    _bufLen = 0;
    _pos = 0;
    _count = 0;
    _duration = 0;
    _error = false;

    // ftyp: QuickTime movie
    box(20, "ftyp");
    putType("qt  ");
    put32(0x00000200);
    putType("qt  ");
    // wide: a spare 8 bytes QuickTime uses to grow mdat to 64 bits (not needed here)
    box(8, "wide");
    // mdat: size is patched in by finish()
    box(0, "mdat");
    return !_error;
  }

  // Append one JPEG frame. timeMs is its capture time in milliseconds since the start of the
  // video. Returns false if the frame couldn't be added (index full or write error).
  bool addFrame(const uint8_t *jpeg, size_t len, uint32_t timeMs) {
    if (!_file || _error || _count >= _maxFrames) return false;
    _sizes[_count] = len;
    _times[_count] = timeMs;
    put(jpeg, len);
    if (_error) return false;
    _count++;
    return true;
  }

  // Write the index (moov), fix up the mdat size, and flush. The caller closes the file.
  // Returns true if the video is complete and playable.
  bool finish() {
    if (!_file) return false;
    if (_count == 0) {
      flush();
      _file = nullptr;
      return false;
    }

    // Frame durations: the time to the next frame. The last frame gets the average.
    _avgDelta = _count > 1 ? (_times[_count - 1] - _times[0]) / (_count - 1) : 100;
    if (_avgDelta == 0) _avgDelta = 1;
    uint32_t total = 0;
    for (uint32_t i = 0; i < _count; i++) total += delta(i);
    _duration = total;
    uint32_t sttsEntries = writeStts(false);

    const uint64_t mdatSize = _pos - MDAT_POS;

    // Atom sizes (each includes its 8-byte header)
    const uint32_t stsdSize = 16 + 86;
    const uint32_t sttsSize = 16 + 8 * sttsEntries;
    const uint32_t stscSize = 28;
    const uint32_t stszSize = 20 + 4 * _count;
    const uint32_t stcoSize = 16 + 4 * _count;
    const uint32_t stblSize = 8 + stsdSize + sttsSize + stscSize + stszSize + stcoSize;
    const uint32_t vmhdSize = 20;
    const uint32_t dhlrSize = hdlrSize("DataHandler");
    const uint32_t dinfSize = 36;
    const uint32_t minfSize = 8 + vmhdSize + dhlrSize + dinfSize + stblSize;
    const uint32_t mdhdSize = 32;
    const uint32_t mhlrSize = hdlrSize("VideoHandler");
    const uint32_t mdiaSize = 8 + mdhdSize + mhlrSize + minfSize;
    const uint32_t tkhdSize = 92;
    const uint32_t trakSize = 8 + tkhdSize + mdiaSize;
    const uint32_t mvhdSize = 108;
    const uint32_t moovSize = 8 + mvhdSize + trakSize;

    box(moovSize, "moov");

    box(mvhdSize, "mvhd");
    put32(0);              // version + flags
    put32(0);              // creation time (no clock)
    put32(0);              // modification time
    put32(TIMESCALE);      // time units per second
    put32(total);          // duration
    put32(0x00010000);     // preferred rate 1.0
    put16(0x0100);         // preferred volume 1.0
    zeros(10);             // reserved
    matrix();
    zeros(24);             // preview time/duration, poster time, selection time/duration, current time
    put32(2);              // next track ID

    box(trakSize, "trak");

    box(tkhdSize, "tkhd");
    put32(0x0000000F);     // version 0, flags: enabled, in movie, in preview, in poster
    put32(0);              // creation time
    put32(0);              // modification time
    put32(1);              // track ID
    put32(0);              // reserved
    put32(total);          // duration
    zeros(8);              // reserved
    put16(0);              // layer
    put16(0);              // alternate group
    put16(0);              // volume (video track: 0)
    put16(0);              // reserved
    matrix();
    put32((uint32_t)_width << 16);   // width, 16.16 fixed point
    put32((uint32_t)_height << 16);  // height

    box(mdiaSize, "mdia");

    box(mdhdSize, "mdhd");
    put32(0);              // version + flags
    put32(0);              // creation time
    put32(0);              // modification time
    put32(TIMESCALE);
    put32(total);
    put16(0);              // language
    put16(0);              // quality

    hdlr("mhlr", "vide", "VideoHandler");

    box(minfSize, "minf");

    box(vmhdSize, "vmhd");
    put32(1);              // version 0, flags 1
    put16(0);              // graphics mode: copy
    zeros(6);              // opcolor

    hdlr("dhlr", "alis", "DataHandler");

    box(dinfSize, "dinf");
    box(28, "dref");
    put32(0);              // version + flags
    put32(1);              // one entry
    box(12, "alis");
    put32(1);              // flags: media data is in this file

    box(stblSize, "stbl");

    box(stsdSize, "stsd");
    put32(0);              // version + flags
    put32(1);              // one sample description
    box(86, "jpeg");       // Photo-JPEG (Motion-JPEG)
    zeros(6);              // reserved
    put16(1);              // data reference index
    put16(0);              // version
    put16(0);              // revision
    putType("appl");       // vendor
    put32(0);              // temporal quality
    put32(512);            // spatial quality (normal)
    put16(_width);
    put16(_height);
    put32(0x00480000);     // 72 dpi horizontal
    put32(0x00480000);     // 72 dpi vertical
    put32(0);              // data size
    put16(1);              // frames per sample
    pascalName("Photo - JPEG", 32);  // compressor name, padded to 32 bytes
    put16(24);             // depth: 24-bit color
    put16(0xFFFF);         // color table ID: none

    box(sttsSize, "stts");  // time to sample: run-length coded frame durations
    put32(0);
    put32(sttsEntries);
    writeStts(true);

    box(stscSize, "stsc");  // sample to chunk: each frame is its own chunk
    put32(0);
    put32(1);
    put32(1);              // first chunk
    put32(1);              // samples per chunk
    put32(1);              // sample description ID

    box(stszSize, "stsz");  // frame sizes
    put32(0);
    put32(0);              // sizes differ, so each one is listed
    put32(_count);
    for (uint32_t i = 0; i < _count; i++) put32(_sizes[i]);

    box(stcoSize, "stco");  // file offset of each frame
    put32(0);
    put32(_count);
    uint32_t offset = DATA_START;
    for (uint32_t i = 0; i < _count; i++) {
      put32(offset);
      offset += _sizes[i];
    }

    flush();

    // Patch the mdat size now that the frame data is complete
    if (!_error) {
      uint8_t b[4] = { (uint8_t)(mdatSize >> 24), (uint8_t)(mdatSize >> 16), (uint8_t)(mdatSize >> 8), (uint8_t)mdatSize };
      if (!_file->seek(MDAT_POS) || _file->write(b, 4) != 4) _error = true;
      _file->flush();
    }
    _file = nullptr;
    return !_error;
  }

  uint32_t frameCount() const { return _count; }
  uint32_t maxFrames() const { return _maxFrames; }
  uint64_t bytesWritten() const { return _pos; }
  // Approximate size of the index written by finish()
  uint32_t indexBytes() const { return 1024 + 16 * _count; }
  // Duration of the finished video in ms (valid after finish())
  uint32_t durationMs() const { return _duration; }
  bool failed() const { return _error; }
  bool isFull() const { return _count >= _maxFrames; }

  // Shortest time between two saved frames in ms: about the rate the camera delivers frames at
  // (0 if fewer than two frames)
  uint32_t minFrameIntervalMs() const {
    uint32_t m = 0;
    for (uint32_t i = 1; i < _count; i++) {
      uint32_t d = _times[i] - _times[i - 1];
      if (d > 0 && (m == 0 || d < m)) m = d;
    }
    return m;
  }

  // Rough number of camera frames that were not saved: each gap between saved frames that is
  // longer than the camera's frame interval counts as the frames that would have fit in it
  uint32_t droppedEstimate() const {
    uint32_t m = minFrameIntervalMs();
    if (m == 0) return 0;
    uint32_t dropped = 0;
    for (uint32_t i = 1; i < _count; i++) {
      uint32_t d = _times[i] - _times[i - 1];
      uint32_t slots = (d + m / 2) / m;  // rounded number of frame intervals in this gap
      if (slots > 1) dropped += slots - 1;
    }
    return dropped;
  }

private:
  static const uint32_t TIMESCALE = 1000;  // durations are in milliseconds
  static const uint32_t MDAT_POS = 28;     // file offset of the mdat header (after ftyp 20 + wide 8)
  static const uint32_t DATA_START = 36;   // first frame starts right after the mdat header

  File *_file = nullptr;
  uint8_t *_buf = nullptr;    // staging buffer (internal, DMA-capable RAM)
  size_t _bufCap = 0;
  size_t _bufLen = 0;
  uint64_t _pos = 0;          // bytes written to the file so far (including the staging buffer)
  bool _error = false;

  uint32_t *_sizes = nullptr; // per-frame JPEG size (PSRAM)
  uint32_t *_times = nullptr; // per-frame capture time in ms (PSRAM)
  uint32_t _maxFrames = 0;
  uint32_t _count = 0;
  uint32_t _avgDelta = 100;
  uint32_t _duration = 0;
  uint16_t _width = 0, _height = 0;

  // Duration of frame i in ms
  uint32_t delta(uint32_t i) const {
    if (i + 1 >= _count) return _avgDelta;
    uint32_t d = _times[i + 1] - _times[i];
    return d ? d : 1;
  }

  // Run-length code the frame durations. Writes the entries if write is true. Returns the number
  // of entries.
  uint32_t writeStts(bool write) {
    uint32_t entries = 0;
    uint32_t i = 0;
    while (i < _count) {
      uint32_t d = delta(i);
      uint32_t run = 1;
      while (i + run < _count && delta(i + run) == d) run++;
      if (write) {
        put32(run);
        put32(d);
      }
      entries++;
      i += run;
    }
    return entries;
  }

  // Write the staging buffer to the file. Every write except the very last is a full buffer, so
  // the file position stays sector-aligned and the SD driver can write many sectors at once.
  void flush() {
    if (_bufLen == 0) return;
    if (!_error && _file->write(_buf, _bufLen) != _bufLen) _error = true;
    _bufLen = 0;
  }

  void put(const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    while (len > 0 && !_error) {
      size_t n = _bufCap - _bufLen;
      if (n > len) n = len;
      memcpy(_buf + _bufLen, p, n);
      _bufLen += n;
      _pos += n;
      p += n;
      len -= n;
      if (_bufLen == _bufCap) flush();
    }
  }

  void put8(uint8_t v) {
    put(&v, 1);
  }
  void put16(uint16_t v) {
    uint8_t b[2] = { (uint8_t)(v >> 8), (uint8_t)v };
    put(b, 2);
  }
  void put32(uint32_t v) {
    uint8_t b[4] = { (uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v };
    put(b, 4);
  }
  void putType(const char *t) {
    put(t, 4);
  }
  void zeros(size_t n) {
    while (n--) put8(0);
  }
  void box(uint32_t size, const char *type) {
    put32(size);
    putType(type);
  }
  // Identity transformation matrix
  void matrix() {
    put32(0x00010000); put32(0); put32(0);
    put32(0); put32(0x00010000); put32(0);
    put32(0); put32(0); put32(0x40000000);
  }
  // Length-prefixed string padded with zeros to a fixed size
  void pascalName(const char *s, size_t fieldSize) {
    size_t n = strlen(s);
    if (n > fieldSize - 1) n = fieldSize - 1;
    put8((uint8_t)n);
    put(s, n);
    zeros(fieldSize - 1 - n);
  }
  static uint32_t hdlrSize(const char *name) {
    return 32 + 1 + strlen(name);
  }
  // QuickTime handler reference atom
  void hdlr(const char *compType, const char *subType, const char *name) {
    box(hdlrSize(name), "hdlr");
    put32(0);              // version + flags
    putType(compType);     // component type
    putType(subType);      // component subtype
    put32(0);              // manufacturer
    put32(0);              // flags
    put32(0);              // flags mask
    size_t n = strlen(name);
    put8((uint8_t)n);
    put(name, n);
  }
};
