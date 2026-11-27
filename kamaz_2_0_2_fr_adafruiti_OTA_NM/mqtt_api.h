#pragma once
#include <Arduino.h>
#include <stdarg.h>

#include "config_manager.h"   // MqttCfg — снимок секции настроек MQTT
#include "logger.h"            // Logger::logf — логи модуля

// Логи модуля: один тег "MQTT" на три файла (mqtt_client/mqtt_disco/mqtt_cfg).
#define MQTT_LOGI(...) Logger::logf(Logger::INFO, "MQTT", __VA_ARGS__)
#define MQTT_LOGW(...) Logger::logf(Logger::WARNING, "MQTT", __VA_ARGS__)
#define MQTT_LOGD(...)                                  \
  do {                                                  \
    if (Logger::verbose()) {                            \
      Serial.printf("[MQTT] ");                         \
      Serial.printf(__VA_ARGS__);                       \
      Serial.println();                                 \
    }                                                   \
  } while (0)

// MQTT контракта кемпера: kemper_ha/MqttContract.md, константы — mqtt_contract.h.
// ТОПИК = <prefix>/<линия>/<узел>/<лист>. Линия (kLine, MAJOR прошивки) —
// отдельный уровень: две линии (2.0.2 и 3.3.0) публикуют в один брокер, и HA по
// уровню линии выбирает свою карточку/пакет, не разбирая payload. Узел (kNode) —
// слот устройства внутри линии; discovery-узел (kNodeId) = "<узел>_<линия>",
// поэтому unique_id/object_id у разных линий и разных устройств не совпадают.
//
// ПОЧЕМУ ЗАГОЛОВОК НАЗЫВАЕТСЯ mqtt_api.h, А НЕ mqtt_client.h: встроенный esp-mqtt
// ядра подключается как <mqtt_client.h> (esp32-libs/.../mqtt/esp-mqtt/include/
// mqtt_client.h), а каталог скетча стоит в списке include ПЕРВЫМ
// (platform.txt: "-I{build.source.path}"). Одноимённый mqtt_client.h в скетче
// затенял бы заголовок ядра, и #include_next не спасает: поиск продолжается
// ПОСЛЕ каталога, найденного по текущему каталогу, и снова упирается в наш же
// файл (#pragma once делает это молчаливым no-op). Поэтому реализация клиента
// живёт в mqtt_client.cpp (там <mqtt_client.h> — уже заголовок ядра), а общий
// интерфейс модуля — здесь.
//
// ЛЕВЕЛЕР БЕЗ HTTP (MqttContract.md, §«Левелер без HTTP»): класс веб-сервера
// ядра, таблица маршрутов и JSON-эндпоинты удалены. Логика, которая жила в
// обработчиках
// (/api/state, /api/config, /api/mode, /api/manual, /api/action), осталась в
// ha_api.cpp и вызывается из mqtt_client.cpp — те же предохранители, новый
// транспорт. Единственный сетевой канал данных — MQTT; ArduinoOTA остаётся.
// (2.0.2: файл перенесён из ветки 3.3.0 без изменения архитектуры; отличие —
// только набор полей cfg и имя версии платы.)
//
// ВСЁ ЖИВЁТ В ЗАДАЧЕ HaTask: mqttTick() вызывается из её цикла (ha_api.cpp,
// haTask), публикация и исполнение команд — только оттуда. Обработчик событий
// esp-mqtt (своя задача ядра) лишь копирует пришедшее сообщение в статическую
// очередь и возвращается.
//
// ВЫКЛЮЧЕНО (haEnabled == false, пункт «HA MQTT» в меню): esp_mqtt_client_init
// не вызывается вовсе — ни задачи esp-mqtt, ни её буферов, ни попыток
// подключения; mqttTick() выходит по первой проверке флага. Переключение
// применяется на следующем такте HaTask без перезагрузки (mqttOnCfgChanged); при
// выключении на ходу сначала публикуется avail=offline (ручной LWT), затем
// esp_mqtt_client_stop + destroy.

namespace mqttk {
constexpr const char* kLine = "2";                // линия (MAJOR): 1-й уровень после prefix
constexpr const char* kNode = "lvl";              // узел: 2-й уровень, ACL %u
constexpr const char* kNodeId = "lvl_2";          // узел discovery: "<узел>_<линия>"
constexpr const char* kDeviceId = "kemper_lvl_2"; // device.identifiers в discovery
constexpr const char* kFwVersion = "2.1.0";       // поле fw в state/meta/discovery (VERSION платы)
constexpr const char* kBranch = "2.0.2";          // имя ветки git (не версия)
}  // namespace mqttk

// Такт модуля из задачи HaTask (5 мс). Единственная точка входа из задач.
void mqttTick(uint32_t now);
// Секция MQTT изменена (меню «HA MQTT», консоль HA HOST/PORT/...): перечитать
// снимок и включить/выключить модуль без перезагрузки.
void mqttOnCfgChanged();

// --- служебный интерфейс для mqtt_disco.cpp и mqtt_cfg.cpp ---
bool mqttUp();                                                      // подключены к брокеру
void mqttPub(const char* topic, const char* payload, bool retain);  // QoS 1
void mqttTopic(char* out, size_t cap, const char* suffix);          // <prefix>/lvl<suffix>
void mqttBase(char* out, size_t cap);                               // <prefix>/lvl (поле "~")
void mqttCfgTopic(char* out, size_t cap, const char* field, bool set);
void mqttDiscoTopic(char* out, size_t cap, const char* component, const char* object);
void mqttAck(const char* id, bool ok, const char* err, const char* data);
void mqttEventPub(const char* type);
// Общий скретч-буфер модуля: снимок состояния и JSON конфига собираются
// последовательно, в одном такте HaTask, поэтому буфер один.
char* mqttScratch();
size_t mqttScratchCap();

// Реализуются в mqtt_disco.cpp / mqtt_cfg.cpp.
void mqttDiscoPublish();   // meta + discovery (retained) и гашение исчезнувших
void mqttCfgPublishAll();  // все cfg/<field> retained, после подключения
bool mqttCfgSetTopic(const char* field, const char* data, size_t len);  // cfg/<field>/set

// --- строковые помощники (у антенны это cfgCopyStr/cfgCat из cfg_store.h) ---
inline void mqttCopyStr(char* out, size_t cap, const char* src) {
  if (!out || !cap) return;
  if (!src) {
    out[0] = '\0';
    return;
  }
  size_t n = strlen(src);
  if (n >= cap) n = cap - 1;
  memcpy(out, src, n);
  out[n] = '\0';
}

inline void mqttCat(char* out, size_t cap, size_t& p, const char* fmt, ...) {
  if (!out || !cap || p >= cap) return;
  va_list ap;
  va_start(ap, fmt);
  const int n = vsnprintf(out + p, cap - p, fmt, ap);
  va_end(ap);
  if (n > 0) {
    p += (size_t)n;
    if (p >= cap) p = cap - 1;
  }
}
