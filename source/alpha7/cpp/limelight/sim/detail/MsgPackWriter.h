// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

namespace limelight::sim::detail {

/**
 * Minimal MessagePack writer for building results envelopes. Writes the subset
 * the camera uses: maps, arrays, strings, doubles, integers, booleans, and nil.
 */
class MsgPackWriter {
 public:
  MsgPackWriter() { m_buffer.reserve(4096); }

  const std::vector<uint8_t>& Bytes() const { return m_buffer; }

  void MapHeader(size_t size) {
    if (size < 16) {
      Put(static_cast<uint8_t>(0x80u | size));
    } else if (size <= 0xFFFFu) {
      Put(0xDE);
      Put(static_cast<uint8_t>((size >> 8) & 0xFFu));
      Put(static_cast<uint8_t>(size & 0xFFu));
    } else {
      Put(0xDF);
      PutUint32(static_cast<uint32_t>(size));
    }
  }

  void ArrayHeader(size_t size) {
    if (size < 16) {
      Put(static_cast<uint8_t>(0x90u | size));
    } else if (size <= 0xFFFFu) {
      Put(0xDC);
      Put(static_cast<uint8_t>((size >> 8) & 0xFFu));
      Put(static_cast<uint8_t>(size & 0xFFu));
    } else {
      Put(0xDD);
      PutUint32(static_cast<uint32_t>(size));
    }
  }

  void String(std::string_view value) {
    size_t len = value.size();
    if (len < 32) {
      Put(static_cast<uint8_t>(0xA0u | len));
    } else if (len <= 0xFFu) {
      Put(0xD9);
      Put(static_cast<uint8_t>(len));
    } else if (len <= 0xFFFFu) {
      Put(0xDA);
      Put(static_cast<uint8_t>((len >> 8) & 0xFFu));
      Put(static_cast<uint8_t>(len & 0xFFu));
    } else {
      Put(0xDB);
      PutUint32(static_cast<uint32_t>(len));
    }
    for (char c : value) {
      Put(static_cast<uint8_t>(c));
    }
  }

  void Bool(bool value) { Put(value ? 0xC3 : 0xC2); }

  void Nil() { Put(0xC0); }

  void Integer(int64_t value) {
    if (value >= 0 && value <= 127) {
      Put(static_cast<uint8_t>(value));
    } else if (value >= -32 && value < 0) {
      Put(static_cast<uint8_t>(value));
    } else {
      Put(0xD3);
      uint64_t bits = static_cast<uint64_t>(value);
      for (int shift = 56; shift >= 0; shift -= 8) {
        Put(static_cast<uint8_t>((bits >> shift) & 0xFFu));
      }
    }
  }

  void Real(double value) {
    Put(0xCB);
    uint64_t bits = std::bit_cast<uint64_t>(value);
    for (int shift = 56; shift >= 0; shift -= 8) {
      Put(static_cast<uint8_t>((bits >> shift) & 0xFFu));
    }
  }

  void Doubles(std::span<const double> values) {
    ArrayHeader(values.size());
    for (double v : values) {
      Real(v);
    }
  }

  void Entry(std::string_view key, std::string_view value) {
    String(key);
    String(value);
  }

  void Entry(std::string_view key, const char* value) {
    Entry(key, std::string_view{value != nullptr ? value : ""});
  }

  void Entry(std::string_view key, double value) {
    String(key);
    Real(value);
  }

  void Entry(std::string_view key, int64_t value) {
    String(key);
    Integer(value);
  }

  void Entry(std::string_view key, bool value) {
    String(key);
    Bool(value);
  }

  void Entry(std::string_view key, std::span<const double> values) {
    String(key);
    Doubles(values);
  }

 private:
  void PutUint32(uint32_t value) {
    Put(static_cast<uint8_t>((value >> 24) & 0xFFu));
    Put(static_cast<uint8_t>((value >> 16) & 0xFFu));
    Put(static_cast<uint8_t>((value >> 8) & 0xFFu));
    Put(static_cast<uint8_t>(value & 0xFFu));
  }

  void Put(uint8_t b) { m_buffer.push_back(b); }

  std::vector<uint8_t> m_buffer;
};

}  // namespace limelight::sim::detail
