// Discovery и манифест (meta) контракта кемпера: kemper_ha/MqttContract.md,
// раздел «Discovery». Публикуется retained сразу после подключения
// (mqtt_client.cpp, onConnectedPublish) и только из задачи HaTask.
//
// Уровень БЕЗ ВЕБ-СТРАНИЦЫ (§«Левелер без HTTP»): блок device не содержит
// ссылки на веб-интерфейс (его нет) и origin — без support_url: подставлять
// адрес несуществующей страницы значило бы врать в карточке устройства HA.
//
// object_id РАВЕН прежнему имени сущности без домена (lvl_angle_x): entity_id в
// HA не меняется, существующие дашборды и шаблоны продолжают работать.
#include <Arduino.h>
#include <Preferences.h>
#include <string.h>

#include "app_version.h"
#include "config_manager.h"
#include "logger.h"
#include "mqtt_api.h"
#include "mqtt_contract.h"

namespace {

constexpr size_t kBufCap = 1024;   // одна discovery-конфигурация целиком
constexpr size_t kTopCap = 96;     // топик discovery < 96 Б
constexpr const char* kNvsNamespace = "lvl";
constexpr const char* kNvsEntities = "mqttEnt";

// Модель в блоке device: та же плата, что у прошивки.
#if defined(CONFIG_IDF_TARGET_ESP32S3)
constexpr const char* kModel = "ESP32-S3";
#elif defined(CONFIG_IDF_TARGET_ESP32)
constexpr const char* kModel = "ESP32";
#else
constexpr const char* kModel = "ESP32";
#endif

// Описание одной сущности. tpl — value_template; cfg != nullptr означает, что
// сущность живёт на паре cfg/<field> + cfg/<field>/set (сущности настроек).
struct Entity {
  const char* comp;      // sensor | binary_sensor | number | switch
  const char* object;    // object_id == unique_id
  const char* name;      // подпись в HA
  const char* tpl;       // value_template (nullptr — не нужен)
  const char* unit;      // единицы измерения
  const char* devClass;  // device_class
  const char* cat;       // entity_category: "diagnostic" | "config"
  uint16_t expire;       // expire_after, с; 0 — поле не волатильное
  const char* cfg;       // поле cfg для сущностей настроек
  const char* extra;     // доп. поля JSON (min/max/step у number)
};

// Волатильным полям (Wi-Fi RSSI) обязателен expire_after — контракт.
const Entity kEnt[] = {
    {"sensor", "lvl_angle_x", "Крен", "{{ value_json.angles.x | round(1) }}", "°", nullptr, nullptr, 0, nullptr, nullptr},
    {"sensor", "lvl_angle_y", "Тангаж", "{{ value_json.angles.y | round(1) }}", "°", nullptr, nullptr, 0, nullptr, nullptr},
    {"sensor", "lvl_mode", "Режим", "{{ value_json.mode }}", nullptr, nullptr, nullptr, 0, nullptr, nullptr},
    {"sensor", "lvl_state", "Состояние", "{{ value_json.state }}", nullptr, nullptr, nullptr, 0, nullptr, nullptr},
    {"sensor", "lvl_pressure_fl", "Перед левый", "{{ value_json.pressure.fl | round(2) }}", "bar", "pressure", nullptr, 0,
     nullptr, nullptr},
    {"sensor", "lvl_pressure_fr", "Перед правый", "{{ value_json.pressure.fr | round(2) }}", "bar", "pressure", nullptr, 0,
     nullptr, nullptr},
    {"sensor", "lvl_pressure_rl", "Зад левый", "{{ value_json.pressure.rl | round(2) }}", "bar", "pressure", nullptr, 0,
     nullptr, nullptr},
    {"sensor", "lvl_pressure_rr", "Зад правый", "{{ value_json.pressure.rr | round(2) }}", "bar", "pressure", nullptr, 0,
     nullptr, nullptr},
    {"sensor", "lvl_master", "Магистраль", "{{ value_json.pressure.master | round(2) }}", "bar", "pressure", nullptr, 0,
     nullptr, nullptr},
    {"sensor", "lvl_temp", "Температура", "{{ value_json.temperature_c | round(1) }}", "°C", "temperature", nullptr, 0,
     nullptr, nullptr},
    {"sensor", "lvl_speed", "Скорость", "{{ value_json.speed_kmh | round(1) }}", "km/h", "speed", nullptr, 0, nullptr,
     nullptr},
    {"sensor", "lvl_stage", "Этап выравнивания", "{{ value_json.leveling.stage }}", nullptr, nullptr, nullptr, 600,
     nullptr, nullptr},
    {"sensor", "lvl_errors", "Ошибок", "{{ value_json.errors.count }}", nullptr, nullptr, "diagnostic", 0, nullptr,
     nullptr},
    {"sensor", "lvl_uptime", "Время работы", "{{ value_json.uptime_s }}", "s", "duration", "diagnostic", 0, nullptr,
     nullptr},
    {"sensor", "lvl_heap", "Свободная память", "{{ value_json.system.heap_free }}", "B", nullptr, "diagnostic", 0,
     nullptr, nullptr},
    {"sensor", "lvl_wifi_rssi", "Wi-Fi уровень", "{{ value_json.wifi.rssi }}", "dBm", "signal_strength", "diagnostic",
     300, nullptr, nullptr},
    {"binary_sensor", "lvl_moving", "Движение", "{{ 'ON' if value_json.moving else 'OFF' }}", nullptr, "motion",
     nullptr, 0, nullptr, nullptr},
    {"binary_sensor", "lvl_movement_mode", "Режим движения", "{{ 'ON' if value_json.movement_mode_active else 'OFF' }}",
     nullptr, "running", nullptr, 0, nullptr, nullptr},
    {"binary_sensor", "lvl_manual_active", "Ручная операция", "{{ 'ON' if value_json.manual.active else 'OFF' }}",
     nullptr, "running", nullptr, 0, nullptr, nullptr},
    {"binary_sensor", "lvl_calibrated", "Откалиброван", "{{ 'ON' if value_json.calibration.completed else 'OFF' }}",
     nullptr, nullptr, "diagnostic", 0, nullptr, nullptr},
    {"binary_sensor", "lvl_pres_sw", "Низкое давление в ресивере",
     "{{ 'ON' if value_json.pres_sw_critical else 'OFF' }}", nullptr, "problem", "diagnostic", 0, nullptr, nullptr},
    {"binary_sensor", "lvl_ota", "Обновление прошивки", "{{ 'ON' if value_json.ota.in_progress else 'OFF' }}",
     nullptr, "running", "diagnostic", 0, nullptr, nullptr},
    {"sensor", "lvl_valve_faults", "Неисправные каналы BTS", "{{ value_json.valve_faults_text }}", nullptr,
     nullptr, "diagnostic", 0, nullptr, nullptr},
    {"sensor", "lvl_ota_status", "Статус обновления", "{{ value_json.ota.status }}", nullptr, nullptr, "diagnostic", 0,
     nullptr, nullptr},
    {"sensor", "lvl_heap_min", "Мин. свободная память", "{{ value_json.system.heap_min }}", "B", nullptr, "diagnostic",
     0, nullptr, nullptr},
    {"sensor", "lvl_wifi_ip", "Wi-Fi адрес", "{{ value_json.wifi.ip }}", nullptr, nullptr, "diagnostic", 0, nullptr,
     nullptr},
    // Настройки: состояние читается из retained cfg/<field>, запись — в .../set.
    {"number", "lvl_pressure_min_fl", "Мин. давление ПЛ", nullptr, "bar", nullptr, "config", 0, "pressureMinFL",
     "\"min\":0.1,\"max\":5,\"step\":0.1"},
    {"number", "lvl_pressure_min_fr", "Мин. давление ПП", nullptr, "bar", nullptr, "config", 0, "pressureMinFR",
     "\"min\":0.1,\"max\":5,\"step\":0.1"},
    {"number", "lvl_pressure_min_rl", "Мин. давление ЗЛ", nullptr, "bar", nullptr, "config", 0, "pressureMinRL",
     "\"min\":0.1,\"max\":5,\"step\":0.1"},
    {"number", "lvl_pressure_min_rr", "Мин. давление ЗП", nullptr, "bar", nullptr, "config", 0, "pressureMinRR",
     "\"min\":0.1,\"max\":5,\"step\":0.1"},
    {"number", "lvl_pressure_max", "Порог срабатывания, макс", nullptr, "bar", nullptr, "config", 0, "pressureMax",
     "\"min\":1,\"max\":8,\"step\":0.1"},
    {"number", "lvl_master_low", "Порог магистрали", nullptr, "bar", nullptr, "config", 0, "masterLowBar",
     "\"min\":0,\"max\":4,\"step\":0.1"},
    {"number", "lvl_deadband", "Зона нечувствительности", nullptr, "bar", nullptr, "config", 0, "pressureDeadband",
     "\"min\":0.05,\"max\":0.5,\"step\":0.05"},
    {"number", "lvl_inflate_delay", "Импульс накачки", nullptr, "s", nullptr, "config", 0, "inflateDelay",
     "\"min\":1,\"max\":10,\"step\":1"},
    {"number", "lvl_release_delay", "Импульс сброса", nullptr, "s", nullptr, "config", 0, "releaseDelay",
     "\"min\":1,\"max\":10,\"step\":1"},
    {"number", "lvl_manual_max", "Макс. время операции", nullptr, "s", nullptr, "config", 0, "manualMaxTimeSec",
     "\"min\":1,\"max\":30,\"step\":1"},
    {"number", "lvl_niv_count", "Порог по нивелиру", nullptr, nullptr, nullptr, "config", 0, "nivCount",
     "\"min\":1,\"max\":20,\"step\":1"},
    {"switch", "lvl_movement_enabled", "Режим движения разрешён", nullptr, nullptr, nullptr, "config", 0,
     "movementEnabled", nullptr},
    {"switch", "lvl_speed_enabled", "Датчик скорости", nullptr, nullptr, nullptr, "config", 0, "speedEnabled", nullptr},
    {"switch", "lvl_pres_sw_enabled", "Контроль PRES_SW", nullptr, nullptr, nullptr, "config", 0, "presSwEnabled",
     nullptr},
    // Выключатель «HA MQTT» есть и в меню на экране платы; HA тоже может его
    // переключить (§«Выключатель» контракта) — значение то же самое.
    {"switch", "lvl_ha_mqtt", "HA MQTT", nullptr, nullptr, nullptr, "config", 0, "haEnabled", nullptr},
};
constexpr size_t kEntCount = sizeof(kEnt) / sizeof(kEnt[0]);

// Хвост object_id после "lvl_": путь сущности в meta ("sensor:lvl/angle_x").
const char* objPath(const char* object) {
  const char* u = strchr(object, '_');
  return u ? u + 1 : object;
}

bool knownEntity(const char* comp, const char* object) {
  for (size_t i = 0; i < kEntCount; i++) {
    if (strcmp(kEnt[i].comp, comp) == 0 && strcmp(kEnt[i].object, object) == 0) return true;
  }
  return false;
}

// Список сущностей этой прошивки в строку NVS: по строке "<comp>|<object>".
void listToString(char* out, size_t cap) {
  size_t p = 0;
  if (out && cap) out[0] = '\0';
  for (size_t i = 0; i < kEntCount; i++) {
    mqttCat(out, cap, p, "%s%s|%s", i ? "\n" : "", kEnt[i].comp, kEnt[i].object);
  }
}

void buildMeta(char* out, size_t cap) {
  size_t p = 0;
  mqttCat(out, cap, p, "{\"fw\":\"%s\",\"branch\":\"%s\",\"proto\":%d,\"entities\":[", mqttk::kFwVersion,
          mqttk::kBranch, (int)KEMPER_MQTT_PROTO);
  for (size_t i = 0; i < kEntCount; i++) {
    mqttCat(out, cap, p, "%s\"%s:%s/%s\"", i ? "," : "", kEnt[i].comp, mqttk::kNodeId,
            objPath(kEnt[i].object));
  }
  mqttCat(out, cap, p, "]}");
}

void buildConfig(const Entity& e, char* out, size_t cap) {
  char base[kTopCap];
  char uid[kTopCap];
  mqttBase(base, sizeof(base));
  // unique_id и object_id = "<узел>_<линия>_<объект>": две линии публикуют в один
  // брокер, и без линии в id HA склеил бы их сущности в одну.
  snprintf(uid, sizeof(uid), "%s_%s", mqttk::kNodeId, objPath(e.object));
  size_t p = 0;
  mqttCat(out, cap, p, "{\"~\":\"%s\",\"name\":\"%s\",\"unique_id\":\"%s\",\"object_id\":\"%s\"", base,
          e.name, uid, uid);
  if (e.cfg) {
    char st[kTopCap];
    char ct[kTopCap];
    mqttCfgTopic(st, sizeof(st), e.cfg, false);
    mqttCfgTopic(ct, sizeof(ct), e.cfg, true);
    mqttCat(out, cap, p, ",\"state_topic\":\"%s\",\"command_topic\":\"%s\"", st, ct);
  } else {
    mqttCat(out, cap, p, ",\"state_topic\":\"~/state\"");
  }
  if (e.tpl) mqttCat(out, cap, p, ",\"value_template\":\"%s\"", e.tpl);
  mqttCat(out, cap, p, ",\"availability_topic\":\"~/avail\",\"availability_mode\":\"all\"");
  if (e.unit) mqttCat(out, cap, p, ",\"unit_of_measurement\":\"%s\"", e.unit);
  if (e.devClass) mqttCat(out, cap, p, ",\"device_class\":\"%s\"", e.devClass);
  if (e.cat) mqttCat(out, cap, p, ",\"entity_category\":\"%s\"", e.cat);
  if (e.expire) mqttCat(out, cap, p, ",\"expire_after\":%u", (unsigned)e.expire);
  if (e.extra) mqttCat(out, cap, p, ",%s", e.extra);
  if (strcmp(e.comp, "switch") == 0) {
    // Приёмник HA присылает "true"/"false" — ровно то, что ждёт takeB в
    // ConfigManager::applyJsonObject, и то же значение хранится в retained cfg.
    mqttCat(out, cap, p, ",\"payload_on\":\"true\",\"payload_off\":\"false\"");
    mqttCat(out, cap, p, ",\"state_on\":\"true\",\"state_off\":\"false\"");
  } else if (strcmp(e.comp, "number") == 0) {
    mqttCat(out, cap, p, ",\"mode\":\"box\"");
  }
  mqttCat(out, cap, p,
          ",\"device\":{\"identifiers\":[\"%s\"],\"name\":\"Левелер Kamaz\",\"manufacturer\":\"Kemper DIY\","
          "\"model\":\"%s\",\"sw_version\":\"%s\"}",
          mqttk::kDeviceId, kModel, mqttk::kFwVersion);
  mqttCat(out, cap, p,
          ",\"origin\":{\"name\":\"kemper-firmware\",\"sw_version\":\"%s\"}}",
          mqttk::kFwVersion);
}

// Обязанность 2 контракта: список сущностей прошлой прошивки/ветки сравнить с
// текущим и погасить config-топики исчезнувших сущностей (пустой retained
// payload = удалить из HA). Иначе после смены ветки остаются фантомы.
void syncEntityList() {
  static char prev[kBufCap];
  static char cur[kBufCap];
  listToString(cur, sizeof(cur));
  size_t n = 0;
  {
    Preferences p;
    if (p.begin(kNvsNamespace, true)) {
      n = p.getString(kNvsEntities, prev, sizeof(prev));
      p.end();
    }
  }
  prev[n < sizeof(prev) ? n : sizeof(prev) - 1] = '\0';
  if (n > 0 && strcmp(prev, cur) == 0) return;  // список тот же — гасить нечего

  if (n > 0) {
    char topic[kTopCap];
    char* save = nullptr;
    for (char* line = strtok_r(prev, "\n", &save); line; line = strtok_r(nullptr, "\n", &save)) {
      char* bar = strchr(line, '|');
      if (!bar) continue;
      *bar = '\0';
      const char* comp = line;
      const char* object = bar + 1;
      if (!object[0] || knownEntity(comp, object)) continue;
      mqttDiscoTopic(topic, sizeof(topic), comp, object);
      mqttPub(topic, "", true);  // пустой payload снимает discovery-конфигурацию
      MQTT_LOGI("discovery %s/%s снят — сущности больше нет", comp, object);
    }
  }

  Preferences p;
  if (p.begin(kNvsNamespace, false)) {
    p.putString(kNvsEntities, cur);  // meta текущей прошивки: с чем сравнивать в следующий раз
    p.end();
  }
}

}  // namespace

void mqttDiscoPublish() {
  if (!mqttUp()) return;
  static char buf[kBufCap];
  static char topic[kTopCap];
  buildMeta(buf, sizeof(buf));
  mqttTopic(topic, sizeof(topic), "/meta");
  mqttPub(topic, buf, true);  // retained: манифест для самоочистки discovery

  for (size_t i = 0; i < kEntCount; i++) {
    buildConfig(kEnt[i], buf, sizeof(buf));
    mqttDiscoTopic(topic, sizeof(topic), kEnt[i].comp, kEnt[i].object);
    mqttPub(topic, buf, true);
  }
  syncEntityList();
}
