#ifndef MOTIONCONTROL_JSON_LITE_H
#define MOTIONCONTROL_JSON_LITE_H
// Minimal JSON reader for the small config files (objects, arrays, strings,
// numbers, true/false/null). Throws std::runtime_error on malformed input.
#include <cctype>
#include <cstdlib>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace json_lite
{
  struct value
  {
    enum kind_t
    {
      null_v,
      bool_v,
      number_v,
      string_v,
      array_v,
      object_v
    } kind = null_v;
    bool b = false;
    double num = 0.0;
    std::string str;
    std::vector<value> arr;
    std::map<std::string, value> obj;

    bool has(const std::string &key) const { return kind == object_v && obj.count(key) != 0; }
    const value &at(const std::string &key) const
    {
      if (!has(key))
        throw std::runtime_error("missing field \"" + key + "\"");
      return obj.at(key);
    }
  };

  class parser
  {
  public:
    explicit parser(const std::string &text) : s_(text) {}

    value parse()
    {
      value v = parse_value();
      skip_ws();
      if (pos_ != s_.size())
        fail("unexpected text after the end");
      return v;
    }

  private:
    const std::string &s_;
    size_t pos_ = 0;

    [[noreturn]] void fail(const std::string &msg) const
    {
      size_t line = 1;
      for (size_t i = 0; i < pos_ && i < s_.size(); ++i)
        if (s_[i] == '\n')
          ++line;
      throw std::runtime_error("JSON line " + std::to_string(line) + ": " + msg);
    }

    void skip_ws()
    {
      while (pos_ < s_.size() && std::isspace(static_cast<unsigned char>(s_[pos_])))
        ++pos_;
    }

    bool consume(char c)
    {
      skip_ws();
      if (pos_ < s_.size() && s_[pos_] == c)
      {
        ++pos_;
        return true;
      }
      return false;
    }

    void expect(char c)
    {
      if (!consume(c))
        fail(std::string("expected '") + c + "'");
    }

    value parse_value()
    {
      skip_ws();
      if (pos_ >= s_.size())
        fail("unexpected end of file");
      const char c = s_[pos_];
      value v;
      if (c == '{')
      {
        ++pos_;
        v.kind = value::object_v;
        if (consume('}'))
          return v;
        do
        {
          skip_ws();
          std::string key = parse_string();
          expect(':');
          if (v.obj.count(key))
            fail("duplicate key \"" + key + "\"");
          v.obj[key] = parse_value();
        } while (consume(','));
        expect('}');
      }
      else if (c == '[')
      {
        ++pos_;
        v.kind = value::array_v;
        if (consume(']'))
          return v;
        do
          v.arr.push_back(parse_value());
        while (consume(','));
        expect(']');
      }
      else if (c == '"')
      {
        v.kind = value::string_v;
        v.str = parse_string();
      }
      else if (s_.compare(pos_, 4, "true") == 0)
      {
        pos_ += 4;
        v.kind = value::bool_v;
        v.b = true;
      }
      else if (s_.compare(pos_, 5, "false") == 0)
      {
        pos_ += 5;
        v.kind = value::bool_v;
      }
      else if (s_.compare(pos_, 4, "null") == 0)
      {
        pos_ += 4;
      }
      else if (c == '-' || std::isdigit(static_cast<unsigned char>(c)))
      {
        const char *begin = s_.c_str() + pos_;
        char *end = nullptr;
        v.kind = value::number_v;
        v.num = std::strtod(begin, &end);
        pos_ += static_cast<size_t>(end - begin);
      }
      else
      {
        fail(std::string("unexpected character '") + c + "'");
      }
      return v;
    }

    std::string parse_string()
    {
      if (pos_ >= s_.size() || s_[pos_] != '"')
        fail("expected a string");
      ++pos_;
      std::string out;
      while (pos_ < s_.size() && s_[pos_] != '"')
      {
        char c = s_[pos_++];
        if (c == '\\' && pos_ < s_.size())
        {
          const char e = s_[pos_++];
          switch (e)
          {
          case 'n': out += '\n'; break;
          case 't': out += '\t'; break;
          case 'r': out += '\r'; break;
          case 'b': out += '\b'; break;
          case 'f': out += '\f'; break;
          default: out += e; break; // \" \\ \/
          }
        }
        else
        {
          out += c;
        }
      }
      if (pos_ >= s_.size())
        fail("unterminated string");
      ++pos_;
      return out;
    }
  };

  inline value parse(const std::string &text) { return parser(text).parse(); }
} // namespace json_lite
#endif // MOTIONCONTROL_JSON_LITE_H
