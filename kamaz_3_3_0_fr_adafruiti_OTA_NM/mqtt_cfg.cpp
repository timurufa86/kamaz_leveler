// Настройки по MQTT (MqttContract.md, раздел «Настройки»): пара
// cfg/<field> (retained, пишет устройство) и cfg/<field>/set (пишет HA).
//
// ЗАПИСЬ НЕ ДУБЛИРУЕТ ПРОВЕРКИ: значение подставляется в тот же JSON, который
// приходил в POST /api/config, и уходит в ConfigManager::applyJsonObject — в те
// же whitelist isSafeConfigKey(), takeF/takeI/takeB и cross-field проверки, что
// остались от REST-пути (ha_api.cpp, haApplyConfigJson). Диапазоны,
// взаимоисключения и нормализация — одни и те же на всех путях.
#include <Arduino.h>
#include <ArduinoJson.h>
#include <string.h>

#include "app_globals.h"
#include "config_manager.h"
#include "ha_api.h"
#include "mqtt_api.h"
#include "mqtt_contract.h"
#include "mutex_guard.h"

namespace {

// Тип значения — только для ПЕЧАТИ: чтение и запись делает applyJsonObject.
enum ValKind : uint8_t { VK_BOOL, VK_INT, VK_MEASURE };

// Имя поля cfg/<field> совпадает с ключом config.json: у левелера конфиг
// плоский, поэтому "section.key" из контракта антенны здесь не нужен.
struct Field {
  const char* name;
  uint8_t kind;
};

// Набор полей, которые имеют смысл из HA: пределы и тайминги пневматики,
// счётчик нивелира и тумблеры подсистем. Заводская калибровка IMU, статический
// IP и учётные данные брокера сюда осознанно НЕ выведены: секреты и сетевые
// адреса правятся только с консоли (HA HOST/PORT/USER/PASS/PREFIX).
const Field kFields[] = {
    {"pressureMinFL", VK_MEASURE},
    {"pressureMinFR", VK_MEASURE},
    {"pressureMinRL", VK_MEASURE},
    {"pressureMinRR", VK_MEASURE},
    {"pressureMax", VK_MEASURE},
    {"masterLowBar", VK_MEASURE},
    {"pressureDeadband", VK_MEASURE},
    {"inflateDelay", VK_INT},
    {"releaseDelay", VK_INT},
    {"manualMaxTimeSec", VK_INT},
    {"nivCount", VK_INT},
    {"movementEnabled", VK_BOOL},
    {"speedEnabled", VK_BOOL},
    {"presSwEnabled", VK_BOOL},
    {"haEnabled", VK_BOOL},  // «HA MQTT»: HA тоже может выключить модуль
};
constexpr size_t kFieldCount = sizeof(kFields) / sizeof(kFields[0]);

const Field* findField(const char* name) {
  if (!name) return nullptr;
  for (size_t i = 0; i < kFieldCount; i++) {
    if (strcmp(kFields[i].name, name) == 0) return &kFields[i];
  }
  return nullptr;
}

// Печать значения в топик: голый скаляр без кавычек ("120.00", "true"). Так
// значение читается и HA, и обратная запись приходит в том виде, который
// принимает takeF/takeI/takeB.
void fmtVal(JsonVariantConst v, uint8_t kind, char* out, size_t cap) {
  if (!out || cap == 0) return;
  out[0] = '\0';
  switch (kind) {
    case VK_BOOL:
      snprintf(out, cap, "%s", v.as<bool>() ? "true" : "false");
      return;
    case VK_INT:
      snprintf(out, cap, "%ld", v.as<long>());
      return;
    default:
      snprintf(out, cap, "%.2f", (double)v.as<float>());
      return;
  }
}

// Присланное значение -> текст (для {"id":..,"value":..} — из JSON, иначе как есть).
void variantToRaw(JsonVariantConst v, char* out, size_t cap) {
  if (!out || cap == 0) return;
  out[0] = '\0';
  if (v.is<bool>()) {
    mqttCopyStr(out, cap, v.as<bool>() ? "true" : "false");
  } else if (v.is<const char*>()) {
    mqttCopyStr(out, cap, v.as<const char*>());
  } else if (v.is<long>()) {
    snprintf(out, cap, "%ld", v.as<long>());
  } else if (v.is<float>()) {
    snprintf(out, cap, "%.3f", (double)v.as<float>());
  }
}

// Конфиг в JSON: тот же ответ, что отдавал GET /api/config (без секретов).
bool loadCfgJson(JsonDocument& d) {
  MutexGuard g(xConfigMutex, pdMS_TO_TICKS(200));
  if (!g) return false;
  ConfigManager::toJson(d.to<JsonObject>(), false);
  return true;
}

void pubField(JsonDocument& d, const Field& f) {
  JsonVariantConst v = d[f.name];
  if (v.isUnbound()) return;
  char val[64];
  fmtVal(v, f.kind, val, sizeof(val));
  char topic[96];
  mqttCfgTopic(topic, sizeof(topic), f.name, false);
  mqttPub(topic, val, true);  // retained: HA видит значение без опроса
}

// Значение, которое нельзя безопасно вложить в JSON-строку, отвергается ДО
// записи: иначе кавычка сделала бы config.json невалидным.
bool rawIsSafe(const char* raw) {
  if (!raw || !raw[0]) return false;
  for (const char* p = raw; *p; p++) {
    if (*p == '"' || *p == '\\' || (uint8_t)*p < 0x20) return false;
  }
  return true;
}

}  // namespace

void mqttCfgPublishAll() {
  if (!mqttUp()) return;
  JsonDocument d;
  if (!loadCfgJson(d)) {
    MQTT_LOGW("конфиг не прочитан — cfg/<field> не опубликованы");
    return;
  }
  for (size_t i = 0; i < kFieldCount; i++) pubField(d, kFields[i]);
}

bool mqttCfgSetTopic(const char* field, const char* data, size_t len) {
  // payload: голое значение ("2.5", "true") либо {"id":"<uuid>","value":<...>} —
  // во втором случае id возвращается в ack, как у cmd.
  char id[40] = "";
  char raw[72] = "";
  JsonDocument d;
  if (len > 0 && data && data[0] == '{' && deserializeJson(d, data, len) == DeserializationError::Ok) {
    mqttCopyStr(id, sizeof(id), d["id"] | "");
    variantToRaw(d["value"], raw, sizeof(raw));
  } else if (len > 0 && data) {
    mqttCopyStr(raw, sizeof(raw), data);  // голый скаляр; длинное обрежется
  }

  const Field* f = findField(field);
  if (!f) {
    mqttAck(id, false, KEMPER_ERR_UNSUPPORTED, "{\"why\":\"field\"}");
    return false;
  }
  if (!rawIsSafe(raw)) {
    mqttAck(id, false, KEMPER_ERR_BADARG, "{\"why\":\"value\"}");
    return false;
  }

  // raw уже JSON-литерал (число или true/false) — подставляется без кавычек.
  char js[96];
  snprintf(js, sizeof(js), "{\"%s\":%s}", f->name, raw);
  char why[48] = "";
  String applied, rejected;
  if (!haApplyConfigJson(js, strlen(js), why, sizeof(why), &applied, &rejected)) {  // те же диапазоны, что у REST
    char dout[160];
    if (strcmp(why, "rejected_fields") == 0) {
      snprintf(dout, sizeof(dout), "{\"field\":\"%s\",\"why\":\"rejected\",\"bad\":\"%s\"}", f->name,
               rejected.c_str());
    } else {
      snprintf(dout, sizeof(dout), "{\"field\":\"%s\",\"why\":\"%s\"}", f->name, why);
    }
    mqttAck(id, false, KEMPER_ERR_BADARG, dout);
    MQTT_LOGW("cfg %s=%s отвергнут (%s)", f->name, raw, why);
    return false;
  }

  // Флеш — сразу: §«Подтверждение записи настройки» требует, чтобы retained
  // cfg/<field> вышел ПОСЛЕ успешной записи в NVS, а не до неё.
  if (!haSaveConfig()) {
    mqttAck(id, false, KEMPER_ERR_BUSY, "{\"reason\":\"save_failed\"}");
    return false;
  }

  // Публикуем ПРИНЯТОЕ значение: диапазоны могли нормализовать присланное.
  d.clear();
  if (loadCfgJson(d)) {
    pubField(d, *f);
    // Тумблер «HA MQTT», переключённый из HA, обязан примениться без перезагрузки.
    if (strcmp(f->name, "haEnabled") == 0) {
      haEnabled = d[f->name].as<bool>();
      mqttOnCfgChanged();
    }
  }
  mqttAck(id, true, nullptr, nullptr);
  mqttEventPub("cfg_saved");
  return true;
}
