#pragma once
#include <ArduinoJson.h>
#include <cmath>
#include <cstring>

// ArduinoJson also accepts non-JSON forms such as +1 and .5.
inline bool jsonNumber(const char* data, size_t& i, size_t length) {
  auto digit = [&]() { return i < length && data[i] >= '0' && data[i] <= '9'; };
  if (data[i] == '-') ++i;
  if (!digit()) return false;
  if (data[i] == '0') ++i;
  else while (digit()) ++i;
  if (i < length && data[i] == '.') {
    ++i;
    if (!digit()) return false;
    while (digit()) ++i;
  }
  if (i < length && (data[i] == 'e' || data[i] == 'E')) {
    ++i;
    if (i < length && (data[i] == '+' || data[i] == '-')) ++i;
    if (!digit()) return false;
    while (digit()) ++i;
  }
  return i < length && strchr(",} \t\r\n", data[i]);
}

// Flat frames from backend/protocol.py. Reject trailing data and duplicate keys.
inline bool decodeCommand(const char* data, size_t length, JsonDocument& doc) {
  if (!length || length > 384 || data[0] != '{' || data[length-1] != '}') return false;
  bool quoted = false;
  size_t fields = 0;
  for (size_t i = 0; i < length; ++i) {
    char c = data[i];
    if (!c || (quoted && (unsigned char)c < 32)) return false;
    if (!quoted && (c == '{' || c == ',' || c == ':')) {
      size_t next = i + 1;
      while (next < length && strchr(" \t\r\n", data[next])) ++next;
      if (next >= length) return false;
      if (c != ':' && data[next] != '"') return false;
      if (c == ':' && !strchr("\"tf", data[next]) && !jsonNumber(data, next, length)) return false;
    }
    if (quoted && c == '\\') {
      if (++i >= length || !data[i] || !strncmp(data+i, "u0000", 5)) return false;
    } else if (c == '"') quoted = !quoted;
    else if (!quoted) {
      if (c == ':') ++fields;
      if ((c == '}' && i+1 != length) || (c == '{' && i) || c == '[' || c == 39) return false;
    }
  }
  if (quoted || deserializeJson(doc, data, length) || doc.size() != fields) return false;
  const char* cmd = doc["cmd"] | "";
  auto is = [&](const char* name) { return !strcmp(cmd, name); };
  auto flag = [&](const char* key) { return doc[key].is<bool>(); };
  auto number = [&](const char* key) {
    return doc[key].is<float>() && std::isfinite(doc[key].as<float>());
  };
  if (is("heartbeat") || is("save_config") || is("reset_config")) return fields == 1;
  if (is("motor_arm")) return fields == 2 && flag("armed");
  if (is("estop")) return fields == 2 && flag("active");
  if (is("set_buzzer")) return fields == 2 && flag("muted");
  if (is("set_alarm")) return fields == 3 && flag("active") && doc["msg"].is<const char*>();
  if (is("servo_test")) return flag("active") && (fields == 2 ||
      (fields == 4 && number("rudder") && number("fin")));
  if (is("set_targets")) return fields > 1 && fields ==
      size_t(1 + number("heading") + number("rpm") + number("roll") + flag("fin_enabled"));
  if (is("set_pid")) return fields == 6 && flag("save") && number("kp") && number("ki") &&
      number("kd") && (doc["loop"] == "heading" || doc["loop"] == "roll" || doc["loop"] == "rpm");
  if (is("servo_cal")) return fields == 8 && flag("save") && flag("reversed") &&
      number("center_us") && number("trim_deg") && number("min_deg") && number("max_deg") &&
      (doc["channel"] == "rudder" || doc["channel"] == "fin");
  return false;
}

inline bool refreshesLink(const char* cmd) {
  return !strcmp(cmd,"heartbeat") || !strcmp(cmd,"motor_arm") || !strcmp(cmd,"estop") ||
         !strcmp(cmd,"servo_test") || !strcmp(cmd,"set_targets");
}
