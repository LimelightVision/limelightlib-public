// Copyright (c) 2026 Limelight Vision. All rights reserved.
// Open Source Software; you can modify and/or share it under the terms of
// the MIT license file in the root directory of this project.

#pragma once

#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace limelight::sim::detail {

/**
 * Minimal JSON value and recursive-descent reader for field map (.fmap),
 * pipeline (.vpr), and glTF JSON chunks.
 */
struct JsonValue {
  using Array = std::vector<JsonValue>;
  using Object = std::map<std::string, JsonValue, std::less<>>;
  using Storage =
      std::variant<std::nullptr_t, bool, double, std::string, Array, Object>;

  Storage data{nullptr};

  bool IsNull() const { return std::holds_alternative<std::nullptr_t>(data); }
  bool IsBool() const { return std::holds_alternative<bool>(data); }
  bool IsNumber() const { return std::holds_alternative<double>(data); }
  bool IsString() const { return std::holds_alternative<std::string>(data); }
  bool IsArray() const { return std::holds_alternative<Array>(data); }
  bool IsObject() const { return std::holds_alternative<Object>(data); }

  double AsNumber() const { return std::get<double>(data); }
  const std::string& AsString() const { return std::get<std::string>(data); }
  const Array& AsArray() const { return std::get<Array>(data); }
  const Object& AsObject() const { return std::get<Object>(data); }
};

class JsonParser {
 public:
  explicit JsonParser(std::string_view text) : m_text(text) {}

  static JsonValue Parse(std::string_view text) {
    JsonParser parser{text};
    JsonValue value = parser.ParseValue();
    parser.SkipWhitespace();
    if (parser.m_pos != parser.m_text.size()) {
      throw parser.Error("trailing characters");
    }
    return value;
  }

 private:
  static constexpr int kMaxDepth = 64;

  JsonValue ParseValue() {
    SkipWhitespace();
    if (m_pos >= m_text.size()) {
      throw Error("unexpected end");
    }
    char c = m_text[m_pos];
    switch (c) {
      case '{':
        return ParseObject();
      case '[':
        return ParseArray();
      case '"':
        return JsonValue{ParseString()};
      case 't':
        Expect("true");
        return JsonValue{true};
      case 'f':
        Expect("false");
        return JsonValue{false};
      case 'n':
        Expect("null");
        return JsonValue{nullptr};
      default:
        return JsonValue{ParseNumber()};
    }
  }

  JsonValue ParseObject() {
    if (++m_depth > kMaxDepth) {
      throw Error("nesting too deep");
    }
    JsonValue::Object out;
    ++m_pos;
    SkipWhitespace();
    if (Peek() == '}') {
      ++m_pos;
      --m_depth;
      return JsonValue{std::move(out)};
    }
    while (true) {
      SkipWhitespace();
      if (Peek() != '"') {
        throw Error("expected key");
      }
      std::string key = ParseString();
      SkipWhitespace();
      if (Peek() != ':') {
        throw Error("expected ':'");
      }
      ++m_pos;
      out.insert_or_assign(std::move(key), ParseValue());
      SkipWhitespace();
      char c = Peek();
      ++m_pos;
      if (c == '}') {
        --m_depth;
        return JsonValue{std::move(out)};
      }
      if (c != ',') {
        throw Error("expected ',' or '}'");
      }
    }
  }

  JsonValue ParseArray() {
    if (++m_depth > kMaxDepth) {
      throw Error("nesting too deep");
    }
    JsonValue::Array out;
    ++m_pos;
    SkipWhitespace();
    if (Peek() == ']') {
      ++m_pos;
      --m_depth;
      return JsonValue{std::move(out)};
    }
    while (true) {
      out.push_back(ParseValue());
      SkipWhitespace();
      char c = Peek();
      ++m_pos;
      if (c == ']') {
        --m_depth;
        return JsonValue{std::move(out)};
      }
      if (c != ',') {
        throw Error("expected ',' or ']'");
      }
    }
  }

  static void AppendUtf8(std::string& out, uint32_t codePoint) {
    if (codePoint <= 0x7Fu) {
      out.push_back(static_cast<char>(codePoint));
    } else if (codePoint <= 0x7FFu) {
      out.push_back(static_cast<char>(0xC0u | (codePoint >> 6)));
      out.push_back(static_cast<char>(0x80u | (codePoint & 0x3Fu)));
    } else if (codePoint <= 0xFFFFu) {
      out.push_back(static_cast<char>(0xE0u | (codePoint >> 12)));
      out.push_back(static_cast<char>(0x80u | ((codePoint >> 6) & 0x3Fu)));
      out.push_back(static_cast<char>(0x80u | (codePoint & 0x3Fu)));
    } else {
      out.push_back(static_cast<char>(0xF0u | (codePoint >> 18)));
      out.push_back(static_cast<char>(0x80u | ((codePoint >> 12) & 0x3Fu)));
      out.push_back(static_cast<char>(0x80u | ((codePoint >> 6) & 0x3Fu)));
      out.push_back(static_cast<char>(0x80u | (codePoint & 0x3Fu)));
    }
  }

  std::string ParseString() {
    ++m_pos;
    std::string out;
    while (true) {
      if (m_pos >= m_text.size()) {
        throw Error("unterminated string");
      }
      char c = m_text[m_pos++];
      if (c == '"') {
        return out;
      }
      if (c != '\\') {
        out.push_back(c);
        continue;
      }
      if (m_pos >= m_text.size()) {
        throw Error("unterminated escape");
      }
      char e = m_text[m_pos++];
      switch (e) {
        case 'n':
          out.push_back('\n');
          break;
        case 't':
          out.push_back('\t');
          break;
        case 'r':
          out.push_back('\r');
          break;
        case 'b':
          out.push_back('\b');
          break;
        case 'f':
          out.push_back('\f');
          break;
        case 'u': {
          if (m_pos + 4 > m_text.size()) {
            throw Error("truncated unicode escape");
          }
          uint32_t codePoint = 0;
          const char* first = m_text.data() + m_pos;
          const char* last = first + 4;
          auto [ptr, ec] = std::from_chars(first, last, codePoint, 16);
          if (ec != std::errc{} || ptr != last) {
            throw Error("bad unicode escape");
          }
          AppendUtf8(out, codePoint);
          m_pos += 4;
          break;
        }
        default:
          out.push_back(e);
          break;
      }
    }
  }

  double ParseNumber() {
    size_t start = m_pos;
    while (m_pos < m_text.size()) {
      char c = m_text[m_pos];
      if ((c >= '0' && c <= '9') || c == '+' || c == '-' || c == '.' ||
          c == 'e' || c == 'E') {
        ++m_pos;
      } else {
        break;
      }
    }
    if (start == m_pos) {
      throw Error(std::string{"unexpected character '"} + m_text[m_pos] + "'");
    }
    std::string token{m_text.substr(start, m_pos - start)};
    char* end = nullptr;
    double value = std::strtod(token.c_str(), &end);
    if (end != token.c_str() + token.size() || !std::isfinite(value)) {
      throw Error("bad number");
    }
    return value;
  }

  void Expect(std::string_view word) {
    if (m_text.substr(m_pos, word.size()) != word) {
      throw Error(std::string{"expected "} + std::string{word});
    }
    m_pos += word.size();
  }

  char Peek() const {
    if (m_pos >= m_text.size()) {
      throw Error("unexpected end");
    }
    return m_text[m_pos];
  }

  void SkipWhitespace() {
    while (m_pos < m_text.size() &&
           std::isspace(static_cast<unsigned char>(m_text[m_pos]))) {
      ++m_pos;
    }
  }

  std::invalid_argument Error(const std::string& message) const {
    return std::invalid_argument("JSON: " + message + " at offset " +
                                 std::to_string(m_pos));
  }

  std::string_view m_text;
  size_t m_pos = 0;
  int m_depth = 0;
};

inline JsonValue ParseJson(std::string_view text) {
  return JsonParser::Parse(text);
}

inline const JsonValue* JsonFind(const JsonValue::Object& obj,
                                 std::string_view key) {
  auto it = obj.find(key);
  return it == obj.end() ? nullptr : &it->second;
}

inline double JsonNumber(const JsonValue::Object& obj, std::string_view key,
                         double fallback) {
  const JsonValue* v = JsonFind(obj, key);
  return (v != nullptr && v->IsNumber()) ? v->AsNumber() : fallback;
}

inline std::string JsonString(const JsonValue::Object& obj,
                              std::string_view key, std::string_view fallback) {
  const JsonValue* v = JsonFind(obj, key);
  return (v != nullptr && v->IsString()) ? v->AsString()
                                         : std::string{fallback};
}

inline std::vector<double> JsonNumbers(const JsonValue::Object& obj,
                                       std::string_view key) {
  const JsonValue* v = JsonFind(obj, key);
  if (v == nullptr || !v->IsArray()) {
    return {};
  }
  const JsonValue::Array& arr = v->AsArray();
  std::vector<double> out;
  out.reserve(arr.size());
  for (const JsonValue& elem : arr) {
    out.push_back(elem.IsNumber() ? elem.AsNumber() : 0.0);
  }
  return out;
}

}  // namespace limelight::sim::detail
