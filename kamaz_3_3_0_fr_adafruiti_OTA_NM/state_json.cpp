#include "state_json.h"

#include "ha_api.h"
#include "mqtt_api.h"
#include "mqtt_contract.h"

// Тело состояния — ровно то, что отдавал GET /api/state: одна функция на бывший
// REST и на MQTT. Здесь только добавляются верхние поля контракта, тело
// сдвигается в том же буфере (второй статический буфер не нужен).
//
// ts — UTC-секунды: NTP на левелере нет (в прошивке нет синхронизации часов),
// поэтому вместо epoch подставляется 0 — врать в поле времени нельзя. Время
// работы устройства видно в теле как uptime_s.
size_t stateJson(char* out, size_t cap) {
  if (!out || cap < 128) {
    if (out && cap) out[0] = '\0';
    return 0;
  }
  String body;
  haStateJson(body);   // сборщик тела (бывший buildStateJson в ha_api.cpp)
  const size_t n = body.length();
  if (n < 3 || n >= cap || body[0] != '{') {  // тело не влезло целиком — не публикуем
    MQTT_LOGW("state: тело %u Б не влезло в буфер %u Б — публикация пропущена", (unsigned)n,
              (unsigned)cap);
    out[0] = '\0';
    return 0;
  }
  char hdr[128];
  const int h = snprintf(hdr, sizeof(hdr),
                         "{\"v\":%d,\"ts\":0,\"line\":\"%s\",\"fw\":\"%s\",\"branch\":\"%s\",",
                         (int)KEMPER_MQTT_PROTO, mqttk::kLine, mqttk::kFwVersion, mqttk::kBranch);
  if (h <= 0 || (size_t)h >= sizeof(hdr)) {
    out[0] = '\0';
    return 0;
  }
  const size_t len = n - 1;  // тело без ведущей '{': у него своя запятая после полей
  if ((size_t)h + len + 1 > cap) {  // заголовок + тело + '\0' обязаны поместиться
    out[0] = '\0';
    return 0;
  }
  memmove(out + h, body.c_str() + 1, len);  // заголовок сам кончается запятой
  memcpy(out, hdr, (size_t)h);
  out[(size_t)h + len] = '\0';
  return (size_t)h + len;
}
