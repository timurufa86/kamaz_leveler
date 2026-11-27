/* Kamaz Leveler — зеркальный датчик наклона (крен/тангаж).
 *
 * Цвета симметричны относительно 0°: зелёный [−g…+g], жёлтый до ±y, далее красный.
 * Конфиг: entity, line (3|2), label, max (по умолчанию 10), green (0.5), yellow (1.5), unit.
 *
 * Источник данных — сущности discovery прошивки по MQTT (веб-сервера у платы нет):
 *   discovery: homeassistant/<component>/lvl_<линия>/<объект>/config
 *   entity_id: sensor.lvl_<линия>_angle_x / sensor.lvl_<линия>_angle_y
 *   топик:     kemper/<линия>/lvl/state (поле angles.x / angles.y)
 * Если entity не задан, он собирается из line: sensor.lvl_3_angle_x по умолчанию
 * (line: "2" — та же карточка для второй линии, сущности lvl_2_*).
 *
 * Карточка не падает, если сущности нет, она unavailable/unknown или hass ещё не
 * пришёл: тогда шкала рисуется, а значение показывается как «—».
 */
class KamazTilt extends HTMLElement {
  constructor() {
    super();
    this.attachShadow({ mode: "open" });
    this._config = {};
    this._hass = null;
    this._raf = 0;
    this._render();
  }

  static getStubConfig() {
    return { entity: "sensor.lvl_3_angle_x", label: "Крен", max: 10 };
  }

  setConfig(config) {
    this._config = config || {};
    this._render();
  }

  set hass(hass) {
    this._hass = hass;
    if (this._raf) return;
    this._raf = requestAnimationFrame(() => {
      this._raf = 0;
      this._render();
    });
  }

  getCardSize() {
    return 3;
  }

  /* Сущность линии: явная entity или sensor.lvl_<линия>_angle_x. */
  _entity() {
    const c = this._config || {};
    if (c.entity) return c.entity;
    const line = String(c.line != null ? c.line : 3);
    return "sensor.lvl_" + line + "_angle_x";
  }

  /* Значение сущности; ok=false — данных нет (нет сущности, unavailable, unknown, hass не пришёл). */
  _value() {
    const ent = this._entity();
    const st = this._hass && this._hass.states ? this._hass.states[ent] : undefined;
    if (!st) return { ok: false, v: 0 };
    const v = parseFloat(st.state);
    if (!Number.isFinite(v)) return { ok: false, v: 0 };
    return { ok: true, v: v };
  }

  _pt(cx, cy, r, deg) {
    const a = (deg * Math.PI) / 180;
    return [cx + r * Math.cos(a), cy - r * Math.sin(a)];
  }

  _arc(cx, cy, r, v1, v2, max) {
    const clamp = (x) => Math.max(-max, Math.min(max, x));
    const a1 = 180 - ((clamp(v1) + max) / (2 * max)) * 180;
    const a2 = 180 - ((clamp(v2) + max) / (2 * max)) * 180;
    const p1 = this._pt(cx, cy, r, a1);
    const p2 = this._pt(cx, cy, r, a2);
    const large = Math.abs(a1 - a2) > 180 ? 1 : 0;
    return "M " + p1[0].toFixed(2) + " " + p1[1].toFixed(2) +
      " A " + r + " " + r + " 0 " + large + " 1 " + p2[0].toFixed(2) + " " + p2[1].toFixed(2);
  }

  _render() {
    const ss = this.shadowRoot;
    if (!ss) return;
    const c = this._config;
    const ent = this._entity();
    const val = this._value();
    let max = Number(c.max != null ? c.max : 10);
    if (!Number.isFinite(max) || max <= 0) max = 10;
    const g = Number(c.green != null ? c.green : 0.5);
    const y = Number(c.yellow != null ? c.yellow : 1.5);
    const unit = c.unit || "°";
    const label = c.label || (ent.endsWith("_y") ? "Тангаж" : "Крен");

    const W = 200,
      H = 128,
      cx = W / 2,
      cy = 104,
      r = 82,
      sw = 14;

    const colGreen = "var(--success-color, #43a047)";
    const colYellow = "var(--warning-color, #ffa600)";
    const colRed = "var(--error-color, #db4437)";
    const colTrack = "var(--divider-color, #e0e0e0)";
    const colText = "var(--primary-text-color, #212121)";
    const colDim = "var(--secondary-text-color, #727272)";

    const seg = (a, b, col) =>
      "<path d=\"" + this._arc(cx, cy, r, a, b, max) + "\" fill=\"none\" stroke=\"" + col +
      "\" stroke-width=\"" + sw + "\" stroke-linecap=\"butt\"/>";

    const zones = [];
    zones.push(seg(-max, max, colTrack));
    zones.push(seg(-g, g, colGreen));
    zones.push(seg(-y, -g, colYellow));
    zones.push(seg(g, y, colYellow));
    zones.push(seg(-max, -y, colRed));
    zones.push(seg(y, max, colRed));

    const v = val.ok ? val.v : 0;
    const ang = 180 - ((Math.max(-max, Math.min(max, v)) + max) / (2 * max)) * 180;
    const np = this._pt(cx, cy, r - 10, ang);
    const nc = val.ok ? colText : colDim;
    const needle = val.ok
      ? "<line x1=\"" + cx + "\" y1=\"" + cy + "\" x2=\"" + np[0].toFixed(2) + "\" y2=\"" +
        np[1].toFixed(2) + "\" stroke=\"" + nc + "\" stroke-width=\"3\" stroke-linecap=\"round\"/>" +
        "<circle cx=\"" + cx + "\" cy=\"" + cy + "\" r=\"6\" fill=\"" + nc + "\"/>"
      : "<line x1=\"" + cx + "\" y1=\"" + cy + "\" x2=\"" + cx + "\" y2=\"" + (cy - (r - 10)) +
        "\" stroke=\"" + nc + "\" stroke-width=\"2\" stroke-dasharray=\"4 4\" stroke-linecap=\"round\"/>" +
        "<circle cx=\"" + cx + "\" cy=\"" + cy + "\" r=\"6\" fill=\"" + nc + "\"/>"

    const text = val.ok ? v.toFixed(2).replace(".", ",") + unit : "—";

    ss.innerHTML = [
      "<style>",
      ":host { display:block; }",
      "ha-card, .card { background: var(--ha-card-background, var(--card-background-color, #fff));",
      "  border-radius: var(--ha-card-border-radius, 12px);",
      "  box-shadow: var(--ha-card-box-shadow, none); padding: 8px 10px 6px; }",
      ".lbl { font: 500 14px var(--paper-font-body1_-_font-family, Roboto, sans-serif); color: " + colDim + "; text-align:center; }",
      ".val { text-align:center; }",
      ".wrap { display:flex; flex-direction:column; align-items:center; }",
      "</style>",
      "<div class=\"card\">",
      "  <div class=\"wrap\">",
      "    <svg viewBox=\"0 0 " + W + " " + H + "\" width=\"100%\" height=\"auto\" role=\"img\" aria-label=\"" + label + "\">",
      zones.join(""),
      needle,
      "      <text x=\"" + cx + "\" y=\"" + (cy - 6) + "\" text-anchor=\"middle\" font-size=\"18\" font-weight=\"600\" fill=\"" +
      (val.ok ? colText : colDim) + "\" font-family=\"Roboto, sans-serif\">" + text + "</text>",
      "    </svg>",
      "    <div class=\"lbl\">" + label + "</div>",
      "  </div>",
      "</div>",
    ].join("");
  }
}

/* Повторная загрузка того же модуля (кэш/обновление ресурса) не должна падать. */
if (!customElements.get("kamaz-tilt")) {
  customElements.define("kamaz-tilt", KamazTilt);
}

window.customCards = window.customCards || [];
if (!window.customCards.some((c) => c && c.type === "kamaz-tilt")) {
  window.customCards.push({
    type: "kamaz-tilt",
    name: "Kamaz Tilt",
    description: "Зеркальный датчик крена/тангажа с цветами от нуля (MQTT discovery, линии 3 и 2)",
  });
}
