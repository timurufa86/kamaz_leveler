#pragma once
/**
 *  ha_api.h — интеграция с Home Assistant по MQTT (2.0.2).
 *
 *  Перенесено из ветки 3.3.0 (там модуль принят и проверен). У платы левелера
 *  веб-интерфейса НЕТ (kemper_ha/MqttContract.md, §«Левелер без HTTP»): класс
 *  веб-сервера ядра, таблица маршрутов, корневая HTML-страница и помощники
 *  отправки JSON удалены полностью. Логика, которая жила в этих обработчиках,
 *  осталась здесь и вызывается из mqtt_client.cpp — те же функции, тот же набор
 *  предохранителей, новый транспорт:
 *
 *    GET  /api/state   → haStateJson()      → topic kemper/lvl/state
 *    GET  /api/config  → haConfigJson()     → topic kemper/lvl/cfg/<field>
 *    POST /api/config  → haApplyConfigJson()→ topic kemper/lvl/cfg/<field>/set
 *    POST /api/mode    → haSetMode()        → topic kemper/lvl/cmd/mode
 *    POST /api/manual  → haManualCommand()  → topic kemper/lvl/cmd/manual
 *    POST /api/action  → haActionCommand()  → topic kemper/lvl/cmd/action
 *
 *  Задача HaTask — сетевой такт (5 мс): haTick() (таймер ручного режима,
 *  отложенное сохранение конфига, отложенная перезагрузка) + mqttTick().
 *  Включение/выключение — пункт «HA MQTT» в меню (haSetEnabled, поле haEnabled).
 */
#include <Arduino.h>
#include <ArduinoJson.h>

/** Задача сетевого такта (TaskPool, стек 6 КБ): haTick + mqttTick. */
void haTask(void *pvParameters);

/** Приостановить/возобновить MQTT на время OTA (освобождает сокеты/кучу). */
void haOtaBegin();
void haOtaEnd();

/** Serial-консоль: строки "HA ..." (ON|OFF|STATUS|STATE|CONFIG|HOST|PORT|USER|PASS|PREFIX). */
bool haHandleSerialCommand(const char *line);

/** Тумблер меню «HA MQTT»: применить и сохранить, без перезагрузки. */
void haSetEnabled(bool enabled);
bool haIsEnabled();

/** Таймеры: авто-стоп ручного, отложенное сохранение, отложенная перезагрузка. */
void haTick();

/** Строка статуса для меню: брокер и состояние связи. */
const char *haStatusText();

/** MQTT подключён к брокеру — индикатор в статус-баре. */
bool haIsOnline();

/* ── Логика бывшего REST-пути; вызывается только из mqtt_client.cpp ── */

/** Тело состояния: тот же JSON, что отдавал GET /api/state. */
void haStateJson(String &out);

/** Тело конфига: тот же JSON, что отдавал GET /api/config (без секретов). */
void haConfigJson(String &out);

/** Бывший POST /api/config: принять JSON настроек.
 *  @param why  — причина отказа: "bad_json" | "empty_object" | "text ошибки" |
 *                "rejected_fields" (тогда см. rejected).
 *  @param applied/rejected — списки полей (может быть nullptr). */
bool haApplyConfigJson(const char *data, size_t len, char *why, size_t whyCap,
                       String *applied = nullptr, String *rejected = nullptr);

/** Бывший POST /api/mode: "auto" | "manual" (регистр не важен). */
bool haSetMode(const char *mode, char *err, size_t errCap);

/** Бывший POST /api/manual:
 *  {"action":"start|stop|pulse","pad":"fl|fr|rl|rr","inflate":true,"seconds":2.0}.
 *  @param dataOut — поля ответа в JSON (для ack.data), может быть nullptr. */
bool haManualCommand(const char *data, size_t len, char *err, size_t errCap,
                     char *dataOut = nullptr, size_t dataCap = 0);

/** Бывший POST /api/action: reset_errors | stop_all | emergency_stop | save | restart. */
bool haActionCommand(const char *name, char *err, size_t errCap);

/** Бывший {"action":"save"}: сохранить конфиг на флеш. */
bool haSaveConfig();

/** Отложенная перегрузка: ack успевает уйти до ESP.restart(). */
void haRequestRestart(uint32_t delayMs = 300);

/** Счётчик исполненных команд (диагностика в state, бывший ha.requests). */
void haNoteCommand();
