const fs = require("fs");
class FakeEl {
  constructor() { this.shadowRoot = null; }
  attachShadow() { this.shadowRoot = { innerHTML: "" }; return this.shadowRoot; }
}
global.HTMLElement = FakeEl;
global.customElements = { _m: new Map(), get(n) { return this._m.get(n); }, define(n, c) { this._m.set(n, c); } };
global.window = {};
global.requestAnimationFrame = (fn) => setTimeout(fn, 0);
const src = fs.readFileSync(process.argv[2], "utf8");
new Function(src)();            // первая «загрузка» модуля
const C = global.customElements.get("kamaz-tilt");
if (!C) { console.log("FAIL: элемент не зарегистрирован"); process.exit(1); }
const cases = [];
function check(name, fn) {
  try { fn(); cases.push([true, name]); } catch (e) { cases.push([false, name + " :: " + e.message]); }
}
check("hass нет вообще -> '—', без исключения", () => {
  const c = new C(); c.setConfig({ entity: "sensor.lvl_3_angle_x" });
  const h = c.shadowRoot.innerHTML;
  if (!h.includes("—")) throw new Error("нет прочерка");
  if (!h.includes("<svg")) throw new Error("нет svg");
});
check("сущности нет в hass.states -> '—'", () => {
  const c = new C(); c.setConfig({ entity: "sensor.lvl_3_nope" }); c.hass = { states: {} };
  c.setConfig({ entity: "sensor.lvl_3_nope" });
  if (!c.shadowRoot.innerHTML.includes("—")) throw new Error("нет прочерка");
});
check("state=unavailable -> '—'", () => {
  const c = new C(); c.setConfig({ entity: "sensor.lvl_3_angle_x" });
  c.hass = { states: { "sensor.lvl_3_angle_x": { state: "unavailable", attributes: {} } } };
  c.setConfig({ entity: "sensor.lvl_3_angle_x" });
  if (!c.shadowRoot.innerHTML.includes("—")) throw new Error("нет прочерка");
});
check("state=unknown -> '—'", () => {
  const c = new C();
  const h = { states: { "sensor.lvl_3_angle_x": { state: "unknown", attributes: {} } } };
  c.hass = h; c.setConfig({ entity: "sensor.lvl_3_angle_x" });
  if (!c.shadowRoot.innerHTML.includes("—")) throw new Error("нет прочерка");
});
check("валидное 1.23 -> '1,23°' и стрелка", () => {
  const c = new C();
  const h = { states: { "sensor.lvl_3_angle_y": { state: "1.23", attributes: {} } } };
  c.hass = h; c.setConfig({ entity: "sensor.lvl_3_angle_y", label: "Тангаж" });
  const html = c.shadowRoot.innerHTML;
  if (!html.includes("1,23°")) throw new Error("значение не отрисовано");
  if (!html.includes("stroke-width=\"3\"")) throw new Error("нет стрелки");
  if (!html.includes("Тангаж")) throw new Error("нет подписи");
});
check("0.00 валиден (не путать с отсутствием данных)", () => {
  const c = new C();
  c.hass = { states: { "sensor.lvl_3_angle_x": { state: "0.00", attributes: {} } } };
  c.setConfig({ entity: "sensor.lvl_3_angle_x" });
  if (!c.shadowRoot.innerHTML.includes("0,00°")) throw new Error("0 не отрисован");
});
check("выброс 100° при max=10 не ломает дугу (клэмп)", () => {
  const c = new C();
  c.hass = { states: { "sensor.lvl_3_angle_x": { state: "100", attributes: {} } } };
  c.setConfig({ entity: "sensor.lvl_3_angle_x", max: 10 });
  if (!c.shadowRoot.innerHTML.includes("100,00°")) throw new Error("значение не показано");
});
check("мусор в конфиге (max=0, max='x') не ломает рендер", () => {
  const c = new C();
  c.hass = { states: { "sensor.lvl_3_angle_x": { state: "1", attributes: {} } } };
  c.setConfig({ entity: "sensor.lvl_3_angle_x", max: 0 });
  c.setConfig({ entity: "sensor.lvl_3_angle_x", max: "x" });
  if (!c.shadowRoot.innerHTML.includes("<svg")) throw new Error("нет svg");
});
check("stub config ссылается на сущность discovery линии 3", () => {
  const s = C.getStubConfig();
  if (s.entity !== "sensor.lvl_3_angle_x") throw new Error("stub entity=" + s.entity);
});
check("без entity сущность берётся по линии 3 по умолчанию", () => {
  const c = new C();
  c.hass = { states: { "sensor.lvl_3_angle_x": { state: "2.5", attributes: {} } } };
  c.setConfig({ max: 10 });
  if (!c.shadowRoot.innerHTML.includes("2,50°")) throw new Error("линия 3 не найдена");
});
check("line: '2' -> сущности линии 2 (lvl_2_angle_x)", () => {
  const c = new C();
  c.hass = { states: { "sensor.lvl_2_angle_x": { state: "3.75", attributes: {} } } };
  c.setConfig({ line: "2", max: 10 });
  if (!c.shadowRoot.innerHTML.includes("3,75°")) throw new Error("линия 2 не найдена");
});
check("подпись по умолчанию: _x -> Крен, _y -> Тангаж", () => {
  const c = new C();
  c.hass = {
    states: {
      "sensor.lvl_2_angle_x": { state: "0.2", attributes: {} },
      "sensor.lvl_2_angle_y": { state: "0.3", attributes: {} },
    },
  };
  c.setConfig({ line: "2", entity: "sensor.lvl_2_angle_x" });
  const x = c.shadowRoot.innerHTML;
  if (!x.includes("Крен")) throw new Error("нет подписи Крен");
  c.setConfig({ line: "2", entity: "sensor.lvl_2_angle_y" });
  if (!c.shadowRoot.innerHTML.includes("Тангаж")) throw new Error("нет подписи Тангаж");
});
check("повторная загрузка модуля не падает (define/register идемпотентны)", () => {
  new Function(src)();
});
check("customCards не дублируется", () => {
  if (window.customCards.length !== 1) throw new Error("customCards=" + window.customCards.length);
});
let bad = 0;
for (const [ok, name] of cases) { if (!ok) bad++; console.log((ok ? "  OK   " : "  FAIL ") + name); }
console.log("ИТОГО: " + (cases.length - bad) + "/" + cases.length + " ok");
process.exit(bad ? 1 : 0);
