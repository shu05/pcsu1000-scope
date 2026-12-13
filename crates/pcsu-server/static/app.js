/* PCSU1000 — клиент веб-осциллографа. Vanilla JS, без CDN.
   Транспорт: бинарные WS-конверты [0x51][u32 seq][f32 fs][f32 fsmv1][f32 fsmv2][i16 gnd]
   [u8 flags][u8 nch][ch1..4096][ch2..4096] LE; рендер по requestAnimationFrame,
   децимация min/max по столбцам канваса. */
"use strict";

// ---------- таблицы из DLL-спеки (зеркало pcsu-core/config.rs) ----------
const VDIV_LABELS = ["2V","1V","0.5V","0.2V","0.1V","50mV","20mV","10mV","5mV"];
const VDIV_MV     = [2000,1000,500,200,100,50,20,10,5];      // индекс 0=2V … 8=5mV
const TIME_LABELS = ["100ms","50ms","20ms","10ms","5ms","2ms","1ms","0.5ms","0.2ms","0.1ms",
  "50µs","20µs","10µs","5µs","2µs","ETS 1GS/s","ETS 1GS/s","ETS 1GS/s","ETS 1GS/s"];
const TIME_S = [.1,.05,.02,.01,.005,.002,.001,5e-4,2e-4,1e-4,50e-6,20e-6,10e-6,5e-6,2e-6,
  .2e-6,.1e-6,.05e-6,.02e-6];
const ETS_FROM = 15;                    // 15..18 — не реализовано (первая версия)
const COUP_LABELS = ["AC","DC","GND"];  // 0,1,2
const SRC_LABELS  = ["CH1","CH2","EXT"];// коды DLL: CH1=0, CH2=1, EXT=2 (wire: 0/2/1 — на сервере)
const EDGE_LABELS = ["▼","▲"];          // 0=neg, 1=pos
const NPTS = 4096, TRIG_IDX = 1024;
const COL = {ch1:"#ffd60a", ch2:"#4cc9f0", trig:"#f0883e", cur:"#c9d1d9", sel:"#ffffff"};

// ---------- состояние ----------
let cfg = {vdiv1:2,vdiv2:2,time:9,ypos1:0,ypos2:0,coup1:1,coup2:1,trgon:false,trgsrc:2,trgedge:1,trglevel:127};
let frame = null, frameAt = 0, streamFps = 0, statusAge = null;
const fbuf = {ch1:new Uint8Array(NPTS), ch2:new Uint8Array(NPTS)};
const ui = {
  vis:[true,true], activeCh:0, shiftN:0, phosphor:false, divLabels:true,
  cursorsOn:false, sel:null, drag:null,
  cur:{x1:TRIG_IDX-800, x2:TRIG_IDX+400, y1:190, y2:66},   // X — номер отсчёта, Y — counts
  meas:{vmax:0,vmin:0,vpp:0,vmean:0,vrms:0,freq:0,period:0,wpos:0,wneg:0,duty:0,rise:0,fall:0},
  mvals:null, frameNo:0, offline:false, lastPostTs:0,
};

const $ = (id) => document.getElementById(id);
// калибровка часовой шкалы по эталонной частоте (поле «Калибр.» в HORIZ):
// множитель ui.fsc переживает перезагрузку страницы (localStorage)
function setFsc(v){ if(!(v>0)||v<0.02||v>50)v=1; ui.fsc=v;
  try{localStorage.setItem("pcsu_fsc",String(v));}catch(e){}
  const el=$("ro-fsc"); if(el)el.textContent="×"+v.toFixed(3); }
try{const v=parseFloat(localStorage.getItem("pcsu_fsc"));if(v>0)setFsc(v);}catch(e){}
const cv = $("scope"), ctx = cv.getContext("2d");
const W = cv.width, H = cv.height, DIVX = 10, DIVY = 8;
const ppdX = W / DIVX, ppdY = H / DIVY;

// ---------- форматирование ----------
function fmtS(s){ if(!isFinite(s)) return "—"; if(s===0) return "0"; const a=Math.abs(s);
  const u=a>=1?["s",1]:a>=1e-3?["ms",1e3]:a>=1e-6?["µs",1e6]:a>=1e-9?["ns",1e9]:["ps",1e12];
  return (s*u[1]).toFixed(a*u[1]<10?3:2)+" "+u[0]; }
function fmtHz(h){ if(!isFinite(h)||h<=0) return "—";
  const u=h>=1e6?["MHz",1e6]:h>=1e3?["kHz",1e3]:["Hz",1];
  return (h/u[1]).toFixed(h/u[1]<10?3:1)+" "+u[0]; }
function fmtV(v){ if(!isFinite(v)) return "—"; const a=Math.abs(v);
  return a<1 ? (v*1e3).toFixed(a*1e3<10?2:1)+" mV" : v.toFixed(a<10?3:2)+" V"; }

// ---------- REST ----------
async function apiPost(path, body){
  ui.lastPostTs = Date.now();
  try{
    const r = await fetch(path, {method:"POST", headers:{"Content-Type":"application/json"},
      body: body?JSON.stringify(body):null});
    const j = await r.json().catch(()=>({}));
    if(j.settings){ cfg = j.settings; syncPanel(); }
    if(j.state) setStateChip(j.state);
    if(j.ok===false && j.error) console.warn(path, j.error);
  }catch(e){ console.warn(path, e); }
}
let cfgPend=null, cfgTimer=0, cfgBusy=false;
function patchCfg(p){                                  // коалесинг: события
  cfgPend = Object.assign(cfgPend||{}, p);             // сливаются, в сеть
  if(cfgBusy || cfgTimer) return;                      // уходит одно финальное
  cfgTimer = setTimeout(()=>{ cfgTimer=0; flushCfg(); }, 100);
}
async function flushCfg(){
  if(!cfgPend) return;
  cfgBusy = true;
  const p = cfgPend; cfgPend = null;
  await apiPost("/api/config", p);
  cfgBusy = false;
  if(cfgPend) cfgTimer = setTimeout(()=>{ cfgTimer=0; flushCfg(); }, 60);
}

async function pollStatus(){
  try{
    const r = await fetch("/api/status"); const s = await r.json();
    ui.offline = (s.state === "offline");
    $("offline-banner").classList.toggle("hidden", !ui.offline);
    setStateChip(s.state);
    $("st-port").textContent = s.port ?? "—";
    streamFps = s.stream_fps ?? 0; statusAge = s.frame_age_ms;
    $("st-fps").textContent = streamFps ? streamFps.toFixed(1) : "—";
    // armed-режим без фронта — картинка держит последний кадр, и это выглядит
    // как зависание (12.12: TrgOn + уровень выше сигнала приняли за «висит,
    // нет сигнала»). Объясняем словами: ждём фронт, а не висим.
    const ageMs = s.frame_age_ms ?? null;
    const waitTrg = (s.state==="running"||s.state==="single")
                    && s.trgon===true && ageMs!=null && ageMs>1500;
    $("st-age").textContent = waitTrg ? "ждём фронт триггера" : (ageMs ?? "—");
    trigLevelLabel();
    $("conn-info").textContent = (s.backend||"") + " · v" + (s.version||"?");
    if(!ui.offline && Date.now() - ui.lastPostTs > 3000 && s.vdiv1 !== undefined){
      cfg = {vdiv1:s.vdiv1,vdiv2:s.vdiv2,time:s.time,ypos1:s.ypos1,ypos2:s.ypos2,
        coup1:s.coup1,coup2:s.coup2,trgon:s.trgon,trgsrc:s.trgsrc,trgedge:s.trgedge,trglevel:s.trglevel};
      syncPanel();
    }
  }catch(e){ /* сервер моргает — дождёмся следующего опроса */ }
}
function setStateChip(st){
  const c = $("state-chip");
  const map = {running:["RUN","running"], stopped:["STOP","stopped"], single:["SINGLE","single"], offline:["OFFLINE","offline"]};
  const [t,cls] = map[st] || map.stopped;
  c.textContent = t; c.className = "chip " + cls;
  $("btn-run").classList.toggle("active", st==="running");
  $("btn-stop").classList.toggle("active", st==="stopped");
  $("btn-single").classList.toggle("active", st==="single");
}

// ---------- WebSocket: бинарные кадры ----------
function wsConnect(){
  const proto = location.protocol === "https:" ? "wss" : "ws";
  const ws = new WebSocket(proto + "://" + location.host + "/ws"); // без хардкода порта
  ws.binaryType = "arraybuffer";
  ws.onmessage = (ev) => {
    const ab = ev.data; if(!(ab instanceof ArrayBuffer) || ab.byteLength < 21) return;
    const dv = new DataView(ab);
    if(dv.getUint8(0) !== 0x51) return; // версия/магия контракта (с 13.12 — две шкалы)
    frame = {
      seq: dv.getUint32(1, true),
      fs: dv.getFloat32(5, true),
      fsmv: dv.getFloat32(9, true),      // полный масштаб CH1, мВ
      fsmv2: dv.getFloat32(13, true),    // полный масштаб CH2, мВ (13.12: у каналов свои шкалы)
      gnd: dv.getInt16(17, true),
      flags: dv.getUint8(19),
      nch: dv.getUint8(20),
    };
    const u8 = new Uint8Array(ab, 21);
    fbuf.ch1.set(u8.subarray(0, NPTS));
    fbuf.ch2.set(u8.subarray(NPTS, NPTS*2));
    frameAt = performance.now();
    if(csvRec) csvIngest(frame);
  };
  ws.onclose = () => setTimeout(wsConnect, 1000);
  ws.onerror = () => ws.close();
}

// ---------- координаты ----------
// цифровой зум поверх настроек прибора: независимый по каждой оси
// Владелец 13.12: зум должен и уменьшать в 100 раз, и увеличивать в 100
// раз — лестница симметрична вокруг ×1, верх отобран на 100 (ручной ввод 0.01..100).
const ZOOM_STEPS = [0.01,0.02,0.05,0.1,0.2,0.5,1,2,5,10,20,50,100];
ui.hz = 1; ui.vz = [1,1]; ui.vPanPx = [0,0]; ui.pan = null; ui.panCh = 0; ui.panMode = "chan";
ui.posV = [0,0];   // Position как вольты смещения трассы
ui.vShiftPx = 0;   // общий вертикальный скролл всего окна — ПИКСЕЛИ, обе трассы одинаково
function zoomStep(cur, dir){
  let i = ZOOM_STEPS.indexOf(cur);
  if(i < 0){ i = 0; while(i < ZOOM_STEPS.length && ZOOM_STEPS[i] < cur) i++; }
  return ZOOM_STEPS[Math.max(0, Math.min(ZOOM_STEPS.length-1, i+dir))];
}
function tPerDiv(){ return TIME_S[cfg.time]; }
// «1.5ms», «200us», «2div» → секунды; NaN при мусоре. div = деления видимой шкалы.
function parseTime(str, divUnit, bareMult){   // «1.5ms»/«2div»/«400mV»; div = деления нужной оси
  const m=/^\s*(-?\d+(?:[.,]\d+)?)\s*(s|ms|\u00b5s|us|ns|ps|div|\u0434\u0435\u043b|v|\u0432|mv|\u043c\u0432)?\s*$/i.exec(String(str||"").replace(/,/g,".").replace(/\u0451/g,"\u0435"));
  if(!m) return NaN;
  const v=parseFloat(m[1]);
  const u=(m[2]||"").toLowerCase();
  const mult={s:1,ms:1e-3,"\u00b5s":1e-6,us:1e-6,ns:1e-9,ps:1e-12,
              div:divUnit, "\u0434\u0435\u043b":divUnit, v:1, "\u0432":1, mv:1e-3, "\u043c\u0432":1e-3}[u || (bareMult===1?"v":"s")];
  return v*mult;
}
function shiftFs(){ return fsNom(); }
// Единые «часы» экрана. Сервер шлёт в кадре НАСТОЯЩУЮ fs: на медленных
// развёртках ПЛИС делает эквивалентную (растянутую) оцифровку с тактом
// ≈122880/tdiv (измерено 12.12 на 5 кГц: P=501 отсчётов при 50ms/дел,
// P=1237 при 20ms/дел), а когда задан эталон PCSU_CAL_FZ — fs = P·f_эталон
// точно. Косметический закон tdiv/409.6 был втрое…втрисоты медленнее
// истины: частотомер показывал 16 Гц вместо 5 кГц (претензия владельца).
//  • fsNom  — геометрия и окно: реальная длительность кадра (10 делений =
//    4096 отсчётов × dt_истина), поэтому трасса всегда заполняет экран;
//  • fsTrue — подписи/измерения: fsNom × ui.fsc (ручная подстройка полем
//    «Калибр. по эталону», если эталон серверу не задан).
function fsNom(){
  if(frame) return frame.fs;
  if(cfg.time < ETS_FROM) return Math.min(122880 / TIME_S[cfg.time], 25.12e6);
  return 1e9;   // ETS: паспортные 1 Гвыб/с
}
function fsTrue(){ return fsNom() * (ui.fsc || 1); }
function refreshShiftUI(){          // ползунок/показометр/поле — всё в единицах времени
  const fs=shiftFs(), t=ui.shiftN/fs, lim=Math.max(3072, Math.round(NPTS*(1-1/ui.hz)));
  const limUs=Math.round(lim/fs*1e6);
  const sl=$("rng-shift"); sl.min=String(-limUs); sl.max=String(limUs); sl.step=String(Math.max(1,Math.round(limUs/500)));
  sl.value=String(Math.round(t*1e6));
  $("ro-shift").textContent=fmtS(t);
  if(document.activeElement!==$("in-shift")) $("in-shift").value = ui.shiftN ? fmtS(t) : "";
}
// Vert shift: движение хранится в пикселях (весь контент едет одинаково при
// любом зуме каналов), а показывается и задаётся в ЕДИНИЦАХ ВЕРТИКАЛЬНОЙ
// ШКАЛЫ активного канала — мВ/В или делениях; знак как у Position: плюс =
// содержимое выше. Ползунок и поле ввода синхронны, менять можно там и там.
function vShiftVolts(){ return -ui.vShiftPx * effVPerDiv(ui.activeCh) / ppdY; }
function setVShiftVolts(v){
  const px=-v/effVPerDiv(ui.activeCh)*ppdY;
  ui.vShiftPx=Math.max(-H,Math.min(H,px));
}
// SA/SPECTRO: тот же пиксельный скролл читаем в ДЕЦИБЕЛАХ вертикальной
// шкалы (жалоба владельца 13.12: в SA Vert shift не делал ничего). Плюс =
// содержимое выше — знак тот же, что у вольтов. REF на экране едет вместе
// с картинкой (effRef), автоподстройка по-прежнему рулит самим sa.ref.
function vShiftDb(){ return -ui.vShiftPx * dbDiv() / ppdY; }
function setVShiftDb(v){
  const px=-v/dbDiv()*ppdY;
  ui.vShiftPx=Math.max(-H,Math.min(H,px));
}
function setVShiftVal(v){ if(ui.mode==="scope") setVShiftVolts(v); else setVShiftDb(v); }
function effRef(){ return sa.ref + vShiftDb(); }
function parseDbDiv(str){                      // SA-поление: "10" | "10dB" | "3div" | "150px"
  const t=String(str).trim().toLowerCase().replace(",",".");
  const m=t.match(/^([-+]?[\d.]+)\s*(db|div|px)?$/); if(!m) return NaN;
  const v=parseFloat(m[1]); if(!isFinite(v)) return NaN;
  const u=m[2]||"db";
  if(u==="div") return v*dbDiv();
  if(u==="px") return -v*dbDiv()/ppdY;
  return v;
}
function refreshVshiftUI(){
  const saMode = ui.mode!=="scope";
  const v = saMode ? vShiftDb() : vShiftVolts();
  // SA: лимит весь экран по dB-шкале; scope: ±10 делений вертикальной шкалы
  const lim = saMode ? DIVY*dbDiv() : 10*effVPerDiv(ui.activeCh);
  const limU=Math.round(lim*1000);
  const sl=$("rng-vshift"); sl.min=String(-limU); sl.max=String(limU);
  sl.step=String(Math.max(1,Math.round(limU/500)));
  sl.value=String(Math.round(v*1000));
  const txt = saMode ? v.toFixed(1)+" dB" : fmtV(v);
  $("ro-vshift").textContent=txt;
  if(document.activeElement!==$("in-vshift"))
    $("in-vshift").value = v ? txt : "";
}
function parseVoltsDiv(str){        // "120mV" | "0.5V" | "3div" | "150px"
  const t=String(str).trim().toLowerCase().replace(",",".");
  let m=t.match(/^([-+]?[\d.]+)\s*(mv|v|div|px)?$/); if(!m) return NaN;
  const v=parseFloat(m[1]); if(!isFinite(v)) return NaN;
  const u=m[2]||"v";
  if(u==="mv") return v/1000;
  if(u==="div") return v*effVPerDiv(ui.activeCh);
  if(u==="px") return -v*effVPerDiv(ui.activeCh)/ppdY;       // пиксели → шкала со знаком вверх
  return v;
}
// Секунды на деление экрана = десятая доля ИСТИННОЙ длительности кадра
// (4096/fs). Кнопка Time/Div выбирает скорость ПЛИС, но на медленных
// развёртках эквивалентная развертка растягивает сигнал: окно кадра
// ≈ tdiv/30, и настоящая цена клетки берётся из fs кадра (она калибруется
// по эталону PCSU_CAL_FZ). Проверка владельца 12.12 ночь: между пиками
// синуса должно выходить ровно 0.2 ms → 5 кГц.
function effTPerDiv(){ return (NPTS / fsNom()) / DIVX / ui.hz; }
// Position — ЭКРАННОЕ смещение в вольтах: ±5 делений текущей шкалы в любую
// сторону, независимо от V/div и зума. Регистру прибора достаётся лишь
// урезанная копия в counts (сам он данные не двигает — проверено).
// Шкала КАНАЛА: раньше оба канала делили шкалу CH1, и выбор 2 В/дел на CH1
// раздувал трассу CH2 вдвое (вечер 13.12). ch=0/1 → мВ/отсчёт своего канала.
function fsmvOf(ch){ return frame ? (ch===1 ? (frame.fsmv2 ?? frame.fsmv) : frame.fsmv) : 1000; }
function voltsPerCount(ch){ return (ch===undefined ? ui.activeCh : ch)===1 ? fsmvOf(1)/256/1000 : fsmvOf(0)/256/1000; }
function trigSrcCh(){ return cfg.trgsrc === 2 ? 0 : cfg.trgsrc; }   // EXT рисуем по шкале CH1
function fmtVolt(v){ return Math.abs(v) < 0.095 ? (v*1000).toFixed(0)+" mV" : v.toFixed(3)+" V"; }
function trigLevelInfo(){
  const gnd = frame ? frame.gnd : 128;
  const volts = (cfg.trglevel - gnd) * voltsPerCount(trigSrcCh());
  let divs = null;
  if(frame) divs = (H/2 - countsToY(cfg.trglevel, trigSrcCh())) / ppdY; // над серединой сетки
  return {volts, divs};
}
function trigLevelLabel(){
  const t = trigLevelInfo();
  let s = fmtVolt(t.volts);
  if(t.divs !== null) s += " · " + (t.divs>=0?"+":"") + t.divs.toFixed(1) + " дел";
  // единственное поле уровня — инлайн-инпут рядом с ползунком: в нём
  // вольты, а деления над сеткой — серой подсказкой (дубль-подпись убрана)
  const inp=$("in-level");
  if(inp){
    inp.placeholder = t.divs !== null
      ? (t.divs>=0?"+":"") + t.divs.toFixed(1) + " дел" : s;
    if(document.activeElement!==inp) inp.value = fmtVolt(t.volts);
  }
}
function setLevelFromText(e){                        // «-0.2V», «-50mV» или «1.5дел»
  const raw=e.target.value; if(!raw.trim()){ return; }
  const ch=trigSrcCh(), vpd=effVPerDiv(ch), t=parseTime(raw, vpd, 1);
  if(!Number.isFinite(t)){ e.target.classList.add("bad"); setTimeout(()=>e.target.classList.remove("bad"),900); trigLevelLabel(); return; }
  let c;
  if(/дел|div/i.test(raw)){                          // деления над серединой сетки — как показывает подпись
    c = yToCounts(H/2 - t/vpd*ppdY, ch);
  } else {                                           // вольты относительно земли
    c = (frame?frame.gnd:119) + t/voltsPerCount(trigSrcCh());
  }
  c=Math.max(0,Math.min(254,Math.round(c)));
  cfg.trglevel=c; $("trglevel").value=String(c); patchCfg({trglevel:c}); trigLevelLabel();
  e.target.value="";
}
function posOffPx(ch){ return -ui.posV[ch] / effVPerDiv(ch) * ppdY + ui.vShiftPx; }
function posField(ch){ const el=$("ro-pos"+ch); if(document.activeElement!==el) el.value=fmtV(ui.posV[ch]); }
function setPosFromText(ev,ch){                 // ручной ввод позиции в вольтах/делений
  const el=ev.target||ev, lim=5*effVPerDiv(ch), v=parseTime(el.value, effVPerDiv(ch), 1);
  if(!isFinite(v)){ el.classList.add("bad"); setTimeout(()=>el.classList.remove("bad"),900); posField(ch); return; }
  ui.posV[ch]=Math.max(-lim, Math.min(lim, v)); syncPosRegs(); syncPanel();
  patchCfg(ch ? {ypos2:cfg.ypos2} : {ypos1:cfg.ypos1});
}
// «×0.2» на кнопке зума = уменьшение в 5 раз: показываем обратный множитель кругло
function invZoom(hz){ const q=1/hz; return q>=10? String(Math.round(q)) : String(Math.round(q*100)/100); }
function setZin(id,v){ const el=$(id); if(el && document.activeElement!==el) el.value="×"+v; }
function zoomFromText(e,axis){                       // «8» или «×8» — точный коэффициент зума
  const m=/[×x]?\s*([\d.,]+)/i.exec(String(e.target.value).replace(/,/g,"."));
  const v=m?parseFloat(m[1]):NaN;
  if(!(Number.isFinite(v)&&v>=0.01&&v<=100)){ e.target.classList.add("bad"); setTimeout(()=>e.target.classList.remove("bad"),900);
    setZin(e.target.id, axis==="h"?ui.hz:ui.vz[axis==="v0"?0:1]); return; }
  if(axis==="h") ui.hz=v; else ui.vz[axis==="v0"?0:1]=v;
  syncPanel(); refreshShiftUI();
}
function syncPosRegs(){ cfg.ypos1 = Math.max(-128, Math.min(127, Math.round(ui.posV[0] / voltsPerCount(0))));
  cfg.ypos2 = Math.max(-128, Math.min(127, Math.round(ui.posV[1] / voltsPerCount(1)))); }
function effVPerDiv(ch){ return VDIV_MV[cfg["vdiv"+(ch+1)]] / 1000 / ui.vz[ch]; }
function nToX(n){ // отсчёт → пиксель (центр = точка триггера минус сдвиг окна)
  const t = (n - TRIG_IDX) / fsNom() - ui.shiftN / fsNom();
  return W/2 + t / effTPerDiv() * ppdX;
}
function xToN(x){
  if(!frame) return TRIG_IDX;
  const t = (x - W/2) / ppdX * effTPerDiv() + ui.shiftN / fsNom();
  return TRIG_IDX + t * fsNom();
}
// POS-регистр прибора на нашем образе данные НЕ сдвигает (замерено: gnd и
// отсчёты при ypos ±100 не меняются ни на LSB) — POS у вендора экранный,
// поэтому сдвиг делаем здесь: +ypos = трасса выше, масштаб в ADC-counts.
function pxPerCount(chIdx){ return fsmvOf(chIdx) / 256 / 1000 / effVPerDiv(chIdx) * ppdY; }
function countsToY(c, chIdx){ // counts → пиксель по масштабу канала (с зумом и паном)
  const k = pxPerCount(chIdx);
  return H/2 - (c - frame.gnd) * k + ui.vPanPx[chIdx] + posOffPx(chIdx);
}
function yToCounts(y, chIdx){
  const k = pxPerCount(chIdx);
  return (H/2 + ui.vPanPx[chIdx] + posOffPx(chIdx) - y) / k + frame.gnd;
}

// ---------- сетка (оффскрин-кэш): непрозрачная для осциллографа,
// прозрачная-только-линии для спектrogram ----------
const grid = document.createElement("canvas"); grid.width=W; grid.height=H;
const gridT = document.createElement("canvas"); gridT.width=W; gridT.height=H;
function paintGrid(c, bg){
  if(bg){ c.fillStyle = "#05070a"; c.fillRect(0,0,W,H); }
  // второстепенные линии — заметно темнее основных (просьба владельца 12.12);
  // в прежней версии вертикальный цикл НЕ сбрасывал цвет на «минорный» после
  // каждой жирной линии, и вся сетка от середины экрана рисовалась ярким
  // цветом делений («второстепенные слишком яркие»)
  c.strokeStyle = "#10161d"; c.lineWidth = 1;
  for(let i=0;i<=DIVX*5;i++){ const x=Math.round(i*ppdX/5)+.5; c.beginPath();
    c.moveTo(x,0); c.lineTo(x,H); if(i%5===0)c.strokeStyle="#232e3a",c.lineWidth=1;else c.strokeStyle="#10161d"; c.stroke(); }
  for(let j=0;j<=DIVY*5;j++){ const y=Math.round(j*ppdY/5)+.5; c.beginPath();
    c.moveTo(0,y); c.lineTo(W,y); if(j%5===0)c.strokeStyle="#232e3a";else c.strokeStyle="#10161d"; c.stroke(); }
  c.globalAlpha = bg?1:0.45;
  c.strokeStyle = "#31404f"; c.lineWidth = 1.2;
  c.beginPath(); c.moveTo(W/2+.5,0); c.lineTo(W/2+.5,H); c.stroke();
  c.beginPath(); c.moveTo(0,H/2+.5); c.lineTo(W,H/2+.5); c.stroke();
  // точки делений центральной оси
  c.fillStyle="#3d4c5c";
  for(let i=1;i<DIVX*5;i++) if(i%5) { const x=i*ppdX/5; c.fillRect(x-1,H/2-1,2,2); }
  for(let j=1;j<DIVY*5;j++) if(j%5) { const y=j*ppdY/5; c.fillRect(W/2-1,y-1,2,2); }
  c.globalAlpha = 1;
}
paintGrid(grid.getContext("2d"), true);
paintGrid(gridT.getContext("2d"), false);

// ---------- измерения (counts-домен, гистерезис вокруг уровня триггера) ----------
function measure(counts, fs, trigLevel){
  const n = counts.length; let mn=255,mx=0,sum=0;
  for(let i=0;i<n;i++){ const c=counts[i]; if(c<mn)mn=c; if(c>mx)mx=c; sum+=c; }
  const mean=sum/n; let sq=0; for(let i=0;i<n;i++){ const d=counts[i]-mean; sq+=d*d; }
  const rms=Math.sqrt(sq/n);
  const res={vmax:mx,vmin:mn,vpp:mx-mn,vmean:mean,vrms:rms,edges:[],period:NaN,freq:NaN,wpos:NaN,wneg:NaN,duty:NaN,rise:NaN,fall:NaN};
  if(mx-mn<6) return res;
  let lo=Math.max(mn+2,Math.min(trigLevel-8,mx-2)), hi=Math.min(mx-2,Math.max(trigLevel+8,mn+2));
  if(hi-lo<4){ lo=mn+(mx-mn)*.3; hi=mn+(mx-mn)*.7; }
  const mid=(lo+hi)/2;
  const cross=(i,j,thr)=>{ // линейная интерполяция пересечения thr между i-1,i
    const a=counts[j-1],b=counts[j]; if(a===b) return j-1;
    return (j-1)+(thr-a)/(b-a); };
  let state = counts[0]>mid?1:0;
  for(let i=1;i<n;i++){ const c=counts[i];
    if(state===0 && c>hi){ res.edges.push({dir:1,t:cross(i-1,i,mid)}); state=1; }
    else if(state===1 && c<lo){ res.edges.push({dir:-1,t:cross(i-1,i,mid)}); state=0; }
  }
  const rs=res.edges.filter(e=>e.dir===1).map(e=>e.t), fs_=res.edges.filter(e=>e.dir===-1).map(e=>e.t);
  const med=a=>{ if(!a.length)return NaN; const s=[...a].sort((x,y)=>x-y); const m=s.length>>1;
    return s.length%2?s[m]:(s[m-1]+s[m])/2; };
  if(rs.length>=2){ const d=[]; for(let i=1;i<rs.length;i++)d.push(rs[i]-rs[i-1]);
    res.period=med(d)/fs; res.freq=1/res.period; }
  const widths=(from,to)=>{ const w=[]; let fi=0;
    for(const t of to){ while(fi<from.length&&from[fi]<=t)fi++; if(fi<from.length){ /*noop*/} }
    // для каждого rising ищем следующий falling (или наоборот)
    const A = from===rs?rs:fs_, B = from===rs?fs_:rs; let bi=0;
    for(const ta of A){ while(bi<B.length&&B[bi]<=ta)bi++; if(bi<B.length)w.push(B[bi]-ta); }
    return w.length?med(w)/fs:NaN; };
  res.wpos=widths(rs,fs_); res.wneg=widths(fs_,rs);
  if(isFinite(res.wpos)&&isFinite(res.period)) res.duty=res.wpos/res.period*100;
  // rise/fall 10..90%
  const v10=mn+(mx-mn)*.1, v90=mn+(mx-mn)*.9;
  const edgeTimes=(from,to,up)=>{ const w=[]; let bi=0; const B=up?fs_:rs; const A=up?rs:fs_;
    for(const ta of A){ while(bi<B.length&&B[bi]<=ta)bi++; if(bi>=B.length)break;
      const tEnd=B[bi]; let a=null,b=null;
      for(let i=Math.ceil(ta);i<Math.floor(tEnd);i++){ const c=counts[i];
        if(up){ if(a===null&&c>=v10)a=cross(i-1,i,v10); if(c>=v90){b=cross(i-1,i,v90);break;} }
        else{ if(a===null&&c<=v90)a=cross(i-1,i,v90); if(c<=v10){b=cross(i-1,i,v10);break;} } }
      if(a!==null&&b!==null)w.push(Math.abs(b-a)); }
    return w.length?med(w)/fs:NaN; };
  res.rise=edgeTimes(rs,fs_,true); res.fall=edgeTimes(fs_,rs,false);
  return res;
}

function recomputeMeasurements(){
  const counts = ui.activeCh===0 ? fbuf.ch1 : fbuf.ch2;
  const raw = measure(counts, fsTrue(), cfg.trglevel);
  const k = (c)=> (c - frame.gnd) * fsmvOf(ui.activeCh) / 256 / 1000; // counts → вольты своей шкалы
  ui.mvals = { ...raw,
    vmaxV:k(raw.vmax), vminV:k(raw.vmin), vppV:k(raw.vpp), vmeanV:k(raw.vmean),
    vrmsV:k(raw.vrms), edges:raw.edges.map(e=>({...e, x:nToX(e.t)})) };
  paintChipValues();
}

// ---------- чипы измерений ----------
const MEAS_DEFS = [
  ["vmax","Vmax",()=>fmtV(ui.mvals?.vmaxV)], ["vmin","Vmin",()=>fmtV(ui.mvals?.vminV)],
  ["vpp","Vpp",()=>fmtV(ui.mvals?.vppV)], ["vmean","Vmean(DC)",()=>fmtV(ui.mvals?.vmeanV)],
  ["vrms","Vrms(AC)",()=>fmtV(ui.mvals?.vrmsV)],
  ["freq","Частота",()=>fmtHz(ui.mvals?.freq)], ["period","Период",()=>fmtS(ui.mvals?.period)],
  ["wpos","+width",()=>fmtS(ui.mvals?.wpos)], ["wneg","−width",()=>fmtS(ui.mvals?.wneg)],
  ["duty","Скважность",()=>isFinite(ui.mvals?.duty)?ui.mvals.duty.toFixed(1)+" %":"—"],
  ["rise","Rise 10→90",()=>fmtS(ui.mvals?.rise)], ["fall","Fall 90→10",()=>fmtS(ui.mvals?.fall)],
];
function buildMeasureBar(){
  const bar = $("measure-bar");
  for(const [id,label] of MEAS_DEFS){
    const d = document.createElement("div");
    d.className = "mchip c1"; d.dataset.id = id;
    d.innerHTML = `<span>${label}</span><span class="v">—</span>`;
    d.onclick = () => { ui.meas[id]=!ui.meas[id]; d.classList.toggle("on", !!ui.meas[id]); paintChipValues(); };
    bar.appendChild(d);
  }
}
function paintChipValues(){
  for(const el of $("measure-bar").children){
    const id = el.dataset.id; const def = MEAS_DEFS.find(d=>d[0]===id);
    const on = !!ui.meas[id];
    el.classList.toggle("c2", ui.activeCh===1);
    el.querySelector(".v").textContent = on && frame && ui.mvals ? (def[2]() ?? "—") : "—";
  }
}

// ---------- отрисовка кадра ----------
function drawTrace(chIdx){
  // «графики рисуй соединяя все точки. сейчас разрывы» (владелец, 13.12):
  // раньше при spp>=1.2 трасса собиралась вертикальными штрихами min-max по
  // столбцам пикселей — на пологих участках штрихи рассыпались в пунктир.
  // Теперь ВСЕГДА одна непрерывная полилиния через каждый отсчёт кадра;
  // колонки min-max больше не нужны: крутые фронты и так соединяются
  // длинными вертикальными звеньями между соседними точками.
  const counts = chIdx===0 ? fbuf.ch1 : fbuf.ch2;
  ctx.strokeStyle = chIdx===0 ? COL.ch1 : COL.ch2;
  ctx.shadowColor = ctx.strokeStyle; ctx.shadowBlur = 8; ctx.lineWidth = 1.6;
  ctx.lineCap = "round"; ctx.lineJoin = "round";
  let nStart = Math.max(0, Math.floor(xToN(0)));
  let nEnd = Math.min(NPTS-1, Math.ceil(xToN(W)));
  if(nEnd <= nStart) { ctx.shadowBlur=0; return; }
  const n0 = xToN(0), nW = xToN(W), k = W / Math.max(1e-9, nW - n0);
  ctx.beginPath();
  for(let j=nStart; j<=nEnd; j++){
    const px = (j - n0) * k;
    const y = Math.max(-4, Math.min(H+4, countsToY(counts[j], chIdx)));
    if(j===nStart) ctx.moveTo(px+.5, y); else ctx.lineTo(px+.5, y);
  }
  ctx.stroke(); ctx.shadowBlur = 0;
  // маркер GND канала у левого края
  const yg = countsToY(frame.gnd, chIdx);
  if(yg>-2&&yg<H+2){ ctx.fillStyle=ctx.strokeStyle; ctx.font="10px monospace";
    ctx.fillText("⏚", 2, Math.max(10,Math.min(H-2,yg-3))); }
}

function drawTrigMarker(){
  if(!cfg.trgon) return;
  const srcCh = cfg.trgsrc===1?1:0; // EXT рисуем по шкале CH1
  const y = countsToY(cfg.trglevel, srcCh);
  if(y<-2||y>H+2) return;
  ctx.save(); ctx.setLineDash([6,4]); ctx.strokeStyle=COL.trig; ctx.lineWidth=1;
  ctx.beginPath(); ctx.moveTo(0,y+.5); ctx.lineTo(W,y+.5); ctx.stroke(); ctx.restore();
  ctx.fillStyle=COL.trig; ctx.font="11px monospace";
  const ti = trigLevelInfo();
  const tl = "TRIG " + (ti.divs!==null ? ((ti.divs>=0?"+":"")+ti.divs.toFixed(1)+" дел") : fmtVolt(ti.volts))
           + (cfg.trgedge?" ▲":" ▼");
  ctx.fillText(tl, W-150, Math.max(12,Math.min(H-4,y-4)));
}

function drawCornerReadouts(){
  ctx.font="11px monospace"; ctx.fillStyle="#8b949e";
  const tl = TIME_LABELS[cfg.time] + (cfg.time>=ETS_FROM?" ETS":"")
    + "  →  " + fmtS(effTPerDiv()) + "/дел";   // кнопка + ДЕЙСТВИТЕЛЬНАЯ цена клетки
  const zoomT = ui.hz>1 ? "  (зум ÷"+ui.hz+")" : ui.hz<1 ? "  (зум ×"+invZoom(ui.hz)+")" : "";
  ctx.fillText("TIME/DIV " + tl + zoomT + "   shift "+ui.shiftN, 8, 14);
  ctx.textAlign="right"; ctx.fillText("fs " + (frame?fmtHz(fsTrue()):"—"), W-8, 14); ctx.textAlign="left";
  const zt=ch=>ui.vz[ch]!==1?(" ×"+ui.vz[ch]+" → "+fmtV(effVPerDiv(ch))+"/div"):"";
  ctx.fillStyle=COL.ch1; ctx.fillText("CH1 "+VDIV_LABELS[cfg.vdiv1]+"/div "+COUP_LABELS[cfg.coup1]+zt(0), 8, H-6);
  ctx.fillStyle=COL.ch2; ctx.textAlign="right";
  ctx.fillText("CH2 "+VDIV_LABELS[cfg.vdiv2]+"/div "+COUP_LABELS[cfg.coup2]+zt(1), W-8, H-6); ctx.textAlign="left";
}

function drawMeasMarkers(){
  const m = ui.mvals; if(!m) return;
  const chIdx = ui.activeCh; const col = chIdx===0?COL.ch1:COL.ch2;
  const counts = chIdx===0?fbuf.ch1:fbuf.ch2;
  const yOf=(c)=>Math.max(-4,Math.min(H+4,countsToY(c,chIdx)));
  ctx.save();
  if(ui.meas.wpos||ui.meas.wneg){
    const up=ui.meas.wpos, dn=ui.meas.wneg; void up; void dn;
    const rs=m.edges.filter(e=>e.dir===1), fs_=m.edges.filter(e=>e.dir===-1);
    const pair = ui.meas.wpos ? [rs[0],fs_.find(t=>t>rs[0])] : [fs_[0],rs.find(t=>t>fs_[0])];
    if(isFinite(pair[0])&&isFinite(pair[1])){
      const x1=nToX(pair[0]), x2=nToX(pair[1]);
      ctx.fillStyle = (chIdx===0?"#ffd60a22":"#4cc9f022");
      ctx.fillRect(Math.min(x1,x2), 0, Math.abs(x2-x1), H);
    }
  }
  if(ui.meas.vpp){
    const px=Math.round(W*0.82)+.5;
    const ymn=yOf(m.vmin), ymx=yOf(m.vmax);
    ctx.strokeStyle=col; ctx.lineWidth=1;
    ctx.beginPath(); ctx.moveTo(px,ymx); ctx.lineTo(px,ymn);
    ctx.moveTo(px-4,ymx); ctx.lineTo(px+4,ymx); ctx.moveTo(px-4,ymn); ctx.lineTo(px+4,ymn); ctx.stroke();
    ctx.fillStyle=col; ctx.font="11px monospace";
    ctx.fillText(fmtV(m.vppV), px+7, (ymx+ymn)/2);
  }
  if((ui.meas.freq||ui.meas.period)&&isFinite(m.period)){
    const rs=m.edges.filter(e=>e.dir===1);
    if(rs.length>=2){
      const x1=nToX(rs[rs.length-2].t), x2=nToX(rs[rs.length-1].t), y=26;
      ctx.strokeStyle=COL.cur; ctx.beginPath();
      ctx.moveTo(x1,y); ctx.lineTo(x2,y);
      ctx.moveTo(x1,y-4);ctx.lineTo(x1,y+4);ctx.moveTo(x2,y-4);ctx.lineTo(x2,y+4);
      ctx.stroke();
      ctx.fillStyle=COL.cur; ctx.fillText(fmtHz(1/m.period), (x1+x2)/2+6, y-4);
    }
  }
  void counts;
  ctx.restore();
}

// координаты курсоров зависят от режима: scope — отсчёты/counts,
// sa — бины/дБ, spectro — только горизонтальные курсоры частоты
function xCurToPx(n){
  if(ui.mode==="scope") return nToX(n);
  if(ui.mode==="sa") return fToX(n*fsTrue()/NPTS);
  return -9999;
}
function yCurToPx(v){
  if(ui.mode==="scope") return Math.max(0,Math.min(H,countsToY(v,ui.activeCh)));
  if(ui.mode==="sa") return Math.max(0,Math.min(H,dbToY(v)));
  return Math.max(0,Math.min(H,fToSpecY(v)));
}
function pxToCurX(x){
  if(ui.mode==="scope") return Math.round(xToN(x));
  return Math.max(1,Math.min(NPTS/2-1, Math.round(xToF(x)*NPTS/fsTrue())));
}
function pxToCurY(y){
  // scope: линейка ходит по всему экрану, а не только по counts 0..255 —
  // при Position/Vert shift видимый диапазон вольтов шире шкалы АЦП
  // (12.12: «не могу поднять линейку выше, упор срабатывает»)
  if(ui.mode==="scope"){
    const v=yToCounts(y,ui.activeCh);
    const a=yToCounts(0,ui.activeCh), b=yToCounts(H,ui.activeCh);
    return Math.round(Math.max(Math.min(a,b), Math.min(Math.max(a,b), v)));
  }
  if(ui.mode==="sa") return +yToDb(y).toFixed(1);
  return Math.round(specYToF(y));
}
// Подписи основных делений шкалы: под каждой жирной вертикальной линией
// — время относительно точки триггера, слева у жирных горизонтальных —
// напряжение относительно земли активного канала. Учитывают цифровой
// зум и панораму, в режимах спектра/спектрограммы не рисуются.
// Жирная горизонтальная линия нуля: там, где шкала показывает 0 вольт
// (уровень GND активного канала). Едет вместе с Position и Vert shift,
// поскольку считает координату через countsToY. (12.12: просьба владельца
// привязать «жирную линию» к нулю шкалы.)
function drawZeroLine(){
  if(!frame || ui.mode!=="scope") return;
  const y = Math.round(countsToY(frame.gnd, ui.activeCh));
  if(y<-2||y>H+2) return;
  ctx.save();
  ctx.strokeStyle="rgba(174,188,203,.55)"; ctx.lineWidth=2;
  ctx.beginPath(); ctx.moveTo(0,y+.5); ctx.lineTo(W,y+.5); ctx.stroke();
  ctx.fillStyle="#aebccb"; ctx.font="10px monospace"; ctx.textBaseline="alphabetic";
  ctx.fillText("0 V", W-32, Math.max(11,Math.min(H-3,y-4)));
  ctx.restore();
}
function drawDivLabels(){
  if(!ui.divLabels || !frame || ui.mode!=="scope") return;
  ctx.save();
  ctx.font="10px monospace"; ctx.textBaseline="alphabetic";
  ctx.fillStyle="#6c7f92";
  for(let i=0;i<=DIVX;i++){
    const x=i*ppdX; if(x<0||x>W) continue;
    const t=(xToN(x)-TRIG_IDX)/fsTrue();
    let tx=x+3; if(tx>W-46) tx=W-46;
    ctx.fillText(fmtS(t),tx,H-16);
  }
  for(let j=0;j<=DIVY;j++){
    const y=j*ppdY; if(y<10||y>H-14) continue;
    const v=(yToCounts(y,ui.activeCh)-frame.gnd)*fsmvOf(ui.activeCh)/256/1000;
    ctx.fillText(fmtV(v),3,y-3);
  }
  ctx.restore();
}

function drawCursors(){
  if(!ui.cursorsOn || !frame) return;
  const c = ui.cur;
  const sel = ui.sel;
  const x1=xCurToPx(c.x1), x2=xCurToPx(c.x2);
  const y1=yCurToPx(c.y1), y2=yCurToPx(c.y2);
  ctx.save(); ctx.lineWidth=1;
  const vline=(x,id)=>{ if(x<-2||x>W+2)return;
    ctx.strokeStyle = sel===id?COL.sel:"#9ea7b3";
    ctx.beginPath(); ctx.moveTo(x+.5,0); ctx.lineTo(x+.5,H); ctx.stroke();
    ctx.fillStyle=ctx.strokeStyle; ctx.beginPath(); // ручка-треугольник сверху
    ctx.moveTo(x-5,0); ctx.lineTo(x+5,0); ctx.lineTo(x,9); ctx.closePath(); ctx.fill(); };
  const hline=(y,id)=>{ ctx.strokeStyle=sel===id?COL.sel:"#9ea7b3";
    ctx.beginPath(); ctx.moveTo(0,y+.5); ctx.lineTo(W,y+.5); ctx.stroke();
    ctx.fillStyle=ctx.strokeStyle; ctx.beginPath(); // ручка справа
    ctx.moveTo(W,y-5); ctx.lineTo(W,y+5); ctx.lineTo(W-9,y); ctx.closePath(); ctx.fill(); };
  vline(x1,"x1"); vline(x2,"x2"); hline(y1,"y1"); hline(y2,"y2");
  ctx.font="11px monospace";
  let readout="";
  if(ui.mode==="scope"){
    const t1=(c.x1-TRIG_IDX)/fsTrue(), t2=(c.x2-TRIG_IDX)/fsTrue();
    ctx.fillStyle=COL.cur;
    if(x1>-2&&x1<W+2) ctx.fillText("X1 "+fmtS(t1), Math.min(W-70,x1+4), H-34);
    if(x2>-2&&x2<W+2) ctx.fillText("X2 "+fmtS(t2), Math.min(W-70,x2+4), H-22);
    const dt=Math.abs(t2-t1), inv=dt>0?1/dt:NaN;
    ctx.fillStyle="#e6edf3";
    ctx.fillText("Δt="+fmtS(dt)+"  1/Δt="+fmtHz(inv), Math.min(W-260,(x1+x2)/2-60), 40);
    const dvV=(c.y1-c.y2)*fsmvOf(ui.activeCh)/256/1000;
    // подписи линеек — в единицах вертикальной шкалы (вольты относительно земли),
    // не в сырых counts АЦП (12.12, просьба владельца)
    const vy1=(c.y1-frame.gnd)*fsmvOf(ui.activeCh)/256/1000, vy2=(c.y2-frame.gnd)*fsmvOf(ui.activeCh)/256/1000;
    // каждая подпись — у своей линейки (12.12: «переставить на вторую линейку»),
    // ΔV — между линейками, как в SA/spectro
    ctx.fillText("Y1 "+fmtV(vy1), W-150, y1-4>12?y1-4:y1+26);
    // Y2 и ΔV — обе подписи на второй линейке (12.12: «ΔV оставь на второй линейке»)
    ctx.fillText("Y2 "+fmtV(vy2)+"   ΔV="+fmtV(dvV), W-260, y2+12<H-4?y2+12:y2-4);
    readout = "Δt "+fmtS(dt)+" | f "+fmtHz(inv)+" | ΔV "+fmtV(dvV);
  } else {
    const f1 = ui.mode==="sa" ? c.x1*fsTrue()/NPTS : c.y1;   // в spectro курсоры частоты — горизонтальные
    const f2 = ui.mode==="sa" ? c.x2*fsTrue()/NPTS : c.y2;
    const df=Math.abs(f2-f1);
    ctx.fillStyle=COL.cur;
    if(x1>-2&&x1<W+2) ctx.fillText("X1 "+fmtHz(f1), Math.min(W-90,x1+4), H-34);
    if(x2>-2&&x2<W+2) ctx.fillText("X2 "+fmtHz(f2), Math.min(W-90,x2+4), H-22);
    ctx.fillStyle="#e6edf3";
    if(ui.mode==="sa")
      ctx.fillText("Δf="+fmtHz(df)+"  1/Δf="+fmtS(df>0?1/df:NaN), Math.min(W-260,(x1+x2)/2-60), 40);
    if(ui.mode==="sa"){
      ctx.fillStyle=COL.cur;
      ctx.fillText("Y1 "+fmtDb(c.y1), W-150, y1-4>12?y1-4:y1+12);
      ctx.fillText("Y2 "+fmtDb(c.y2), W-150, y2+12<H-4?y2+12:y2-4);
      const dd=Math.abs(c.y1-c.y2).toFixed(1);
      ctx.fillStyle="#e6edf3"; ctx.fillText("Δ "+dd+" dB", W-150, (y1+y2)/2);
      readout = "Δf "+fmtHz(df)+" | 1/Δf "+fmtS(df>0?1/df:NaN)+" | Δ "+dd+" dB";
    } else {
      ctx.fillStyle=COL.cur;
      ctx.fillText("F1 "+fmtHz(f1), W-150, y1-4>12?y1-4:y1+12);
      ctx.fillText("F2 "+fmtHz(f2), W-150, y2+12<H-4?y2+12:y2-4);
      ctx.fillStyle="#e6edf3"; ctx.fillText("Δf="+fmtHz(df), W-150, (y1+y2)/2);
      readout = "Δf "+fmtHz(df)+" | F1 "+fmtHz(f1)+" | F2 "+fmtHz(f2);
    }
  }
  ctx.restore();
  $("cursor-readout").textContent = readout;
}

function drawNoSignal(){
  ctx.save(); ctx.fillStyle="#3d4c5c"; ctx.font="20px monospace"; ctx.textAlign="center";
  ctx.fillText(ui.offline ? "ПРИБОР НЕ ПОДКЛЮЧЁН" : "НЕТ КАДРОВ — нажмите RUN или SINGLE", W/2, H/2-8);
  ctx.font="12px monospace";
  if(ui.offline) ctx.fillText("(симулятор: --sim; статус: /api/status)", W/2, H/2+14);
  ctx.textAlign="left"; ctx.restore();
}

// ---------- Спектроанализатор / Спектрограмма (БПФ 4096 на клиенте) ----------
ui.mode = "scope";                       // "scope" | "sa" | "spectro"
const SA_MODES = ["scope","sa","spectro"];
const SA_WINS  = ["RECT","HANN","HAMM","BLACKM"];
const SA_DIVS  = [5,10,20];
const SA_UNITS = ["dBµV","dBFS"];
const sa = {
  winIdx:1, divIdx:1, logX:false, unit:0, peak:true, avgPct:50, ref:-20,
  autoRef:true,                              // REF сам подстраивается под шум/пик
  avg:[new Float32Array(NPTS/2), new Float32Array(NPTS/2)], init:[false,false],
  cacheSeq:[-1,-1], cacheSp:[null,null], lastFs:0,
  lastSeq:-1, spec:null, sctx:null, colImg:null,
};
function makeFFT(n){
  let bits=0; while((1<<bits)<n)bits++;
  const rev=new Uint32Array(n);
  for(let i=0;i<n;i++){ let r=0,x=i; for(let b=0;b<bits;b++){ r=(r<<1)|(x&1); x>>=1; } rev[i]=r; }
  const cosT=new Float64Array(n>>1), sinT=new Float64Array(n>>1);
  for(let i=0;i<n>>1;i++){ cosT[i]=Math.cos(2*Math.PI*i/n); sinT[i]=Math.sin(2*Math.PI*i/n); }
  return function(re,im){                       // итеративное Купа-Тьюки, in-place
    for(let i=0;i<n;i++){ const j=rev[i]; if(j>i){
      let t=re[i];re[i]=re[j];re[j]=t; t=im[i];im[i]=im[j];im[j]=t; } }
    for(let len=2;len<=n;len<<=1){ const half=len>>1, step=n/len;
      for(let i=0;i<n;i+=len){
        for(let j=0,k=0;j<half;j++,k+=step){
          const wr=cosT[k], wi=-sinT[k];
          const ar=re[i+j+half], ai=im[i+j+half];
          const qr=ar*wr-ai*wi, qi=ar*wi+ai*wr;
          re[i+j+half]=re[i+j]-qr; im[i+j+half]=im[i+j]-qi;
          re[i+j]+=qr; im[i+j]+=qi;
        } } }
  };
}
const fftPlan = makeFFT(NPTS);
const WINF=[null,null,null,null];
function windowCoef(kind){
  if(WINF[kind]) return WINF[kind];
  const w=new Float64Array(NPTS); let cg=0;
  for(let i=0;i<NPTS;i++){ let v=1;
    if(kind===1)      v=0.5-0.5*Math.cos(2*Math.PI*i/NPTS);
    else if(kind===2) v=0.54-0.46*Math.cos(2*Math.PI*i/NPTS);
    else if(kind===3) v=0.42659-0.49936*Math.cos(2*Math.PI*i/NPTS)+0.07882*Math.cos(4*Math.PI*i/NPTS);
    w[i]=v; cg+=v; }
  return WINF[kind]={w, cg:cg/NPTS};            // cg — когерентный выигрыш окна
}
function dbUnit(dbuV){                           // dBµV → выбранная единица
  if(sa.unit===0) return dbuV;
  const fsRmsUv = fsmvOf(ui.activeCh)*1000/Math.SQRT2;   // 0 dBFS по шкале канала
  return dbuV - 20*Math.log10(Math.max(1e-9, fsRmsUv));
}
function fmtDb(d){ return isFinite(d)? d.toFixed(1)+" "+SA_UNITS[sa.unit] : "—"; }
// Верхняя граница REF по физике шкалы: dBµV — полный масштаб ±8 В (RMS
// синуса ≈135 дБмкВ) + запас; dBFS — около нуля по определению. Прежний
// жёсткий потолок 80 дБмкВ резал авторежим на больших сигналах: пик 122
// дБмкВ упирался в REF 80 и обрезался выше края (жалоба владельца 13.12).
function refTop(){ return sa.unit===0 ? 140 : 10; }
function specOf(chIdx){                          // спектр канала в дБ, с усреднением
  if(sa.lastFs!==frame.fs){                      // смена развёртки → новая частотная сетка
    sa.lastFs=frame.fs; sa.init=[false,false]; sa.cacheSeq=[-1,-1];
    if(sa.sctx){ sa.sctx.fillStyle="#05070a"; sa.sctx.fillRect(0,0,W,H); }
  }
  if(sa.cacheSeq[chIdx]===frame.seq) return sa.cacheSp[chIdx];
  const counts = chIdx===0 ? fbuf.ch1 : fbuf.ch2;
  const {w,cg} = windowCoef(sa.winIdx);
  let mean=0; for(let i=0;i<NPTS;i++) mean+=counts[i]; mean/=NPTS;   // убрать DC
  const kUv = fsmvOf(chIdx)/256/1000*1e6;         // counts → микровольты по шкале канала
  for(let i=0;i<NPTS;i++){ reA[i]=(counts[i]-mean)*w[i]*kUv; imA[i]=0; }
  fftPlan(reA,imA);
  const out=sa.avg[chIdx], a=Math.min(.95, sa.avgPct/100), half=NPTS/2;
  for(let k=0;k<half;k++){
    const mag=Math.hypot(reA[k],imA[k]);
    const amp=mag*2/(NPTS*cg);                   // мкВ амплитуды синуса
    let db=amp>0? 20*Math.log10(amp/Math.SQRT2) : -160;   // RMS → dBµV
    if(!isFinite(db)) db=-160;
    db=dbUnit(db);
    out[k]=(sa.init[chIdx]&&a>0)? a*out[k]+(1-a)*db : db;
  }
  sa.init[chIdx]=true;
  sa.cacheSeq[chIdx]=frame.seq;
  return sa.cacheSp[chIdx]=out;
}
const reA=new Float64Array(NPTS), imA=new Float64Array(NPTS);
// --- оси ---
function fMax(){ return fsTrue()/2; }
function fMinLog(){ return Math.max(1, fsTrue()/NPTS); }
function fToX(f){
  if(!sa.logX) return f/fMax()*W;
  const a=Math.log10(fMinLog()), b=Math.log10(fMax());
  return (Math.log10(Math.max(f,fMinLog()))-a)/(b-a)*W;
}
function xToF(x){
  if(!sa.logX) return Math.max(0, x/W*fMax());
  const a=Math.log10(fMinLog()), b=Math.log10(fMax());
  return Math.pow(10, a+(b-a)*x/W);
}
function fToSpecY(f){                            // вертикаль спектrogram: вверх = fs/2
  if(!sa.logX) return H*(1-f/fMax());
  const a=Math.log10(fMinLog()), b=Math.log10(fMax());
  return H*(1-(Math.log10(Math.max(f,fMinLog()))-a)/(b-a));
}
function specYToF(y){
  if(!sa.logX) return (1-y/H)*fMax();
  const a=Math.log10(fMinLog()), b=Math.log10(fMax());
  return Math.pow(10, a+(b-a)*(1-y/H));
}
function dbDiv(){ return SA_DIVS[sa.divIdx]; }
function dbToY(d){ return (effRef()-d)/dbDiv()*ppdY; }
function yToDb(y){ return effRef() - y/ppdY*dbDiv(); }
function specColMax(sp,px){                      // максимум дБ в столбце пикселей
  const f0=xToF(px-0.5), f1=xToF(px+0.5);
  let k0=Math.max(1,Math.floor(f0*NPTS/fsTrue()));
  let k1=Math.min(NPTS/2-1,Math.ceil(f1*NPTS/fsTrue()));
  if(k1<k0) k1=k0;
  let mx=-160; for(let k=k0;k<=k1;k++){ const v=sp[k]; if(v>mx)mx=v; }
  return mx;
}
function specAtF(sp,f){
  let k=Math.round(f*NPTS/fsTrue());
  k=Math.max(1,Math.min(NPTS/2-1,k));
  return sp[k];
}
// --- отрисовка SA ---
function drawSA(){
  ctx.drawImage(grid,0,0);
  let peak={db:-160,k:2};                        // пропуск бина 0–1: остаточное DC-растекание
  for(const ch of [1,0]) if(ui.vis[ch]){
    const sp=specOf(ch);
    ctx.strokeStyle=ch===0?COL.ch1:COL.ch2; ctx.shadowColor=ctx.strokeStyle; ctx.shadowBlur=6;
    ctx.lineWidth=1.5; ctx.lineCap="round"; ctx.beginPath();
    for(let px=0;px<=W;px++){
      const db=specColMax(sp,px);
      const y=Math.max(1,Math.min(H-1,dbToY(db)));
      if(px===0) ctx.moveTo(.5,y); else ctx.lineTo(px+.5,y);
      if(ch===ui.activeCh && db>peak.db) peak={db,k:Math.max(2,Math.round(xToF(px)*NPTS/fsTrue()))};
    }
    ctx.stroke(); ctx.shadowBlur=0;
  }
  // оси: дБ справа, частота снизу
  ctx.font="10px monospace"; ctx.fillStyle="#8b949e";
  for(let j=0;j<=DIVY;j++) ctx.fillText((effRef()-j*dbDiv()).toFixed(0), W-42, Math.min(H-2,j*ppdY+11));
  ctx.textAlign="center";
  if(!sa.logX){ for(let i=1;i<=DIVX;i++) ctx.fillText(fmtHz(fMax()*i/DIVX), i*ppdX, H-20); }
  else { const a=Math.ceil(Math.log10(fMinLog())), b=Math.floor(Math.log10(fMax()));
    for(let p=a;p<=b;p++){ const x=fToX(Math.pow(10,p)); if(x>16&&x<W-16) ctx.fillText(fmtHz(Math.pow(10,p)), x, H-20); } }
  ctx.textAlign="left";
  if(sa.peak && peak.db > effRef()-DIVY*dbDiv()+2){
    const f=peak.k*fsTrue()/NPTS, x=fToX(f);
    ctx.save(); ctx.setLineDash([5,4]); ctx.strokeStyle=COL.trig; ctx.lineWidth=1;
    ctx.beginPath(); ctx.moveTo(x+.5,0); ctx.lineTo(x+.5,H); ctx.stroke(); ctx.restore();
    ctx.fillStyle=COL.trig; ctx.font="11px monospace";
    ctx.fillText("M "+fmtHz(f)+"  "+fmtDb(peak.db), Math.min(W-230,x+6), 26);
  }
}
// --- спектrogram (водянойfall: x — время, y — частота, цвет — дБ) ---
const CMAP=(()=>{
  const stops=[[0,[5,7,10]],[.2,[20,32,84]],[.4,[15,139,189]],[.6,[46,204,113]],
               [.75,[255,214,10]],[.88,[255,87,34]],[1,[255,255,255]]];
  const lut=new Uint8Array(256*3);
  for(let i=0;i<256;i++){ const t=i/255; let a=stops[0], b=stops[stops.length-1];
    for(let s=0;s<stops.length-1;s++) if(t>=stops[s][0]&&t<=stops[s+1][0]){ a=stops[s]; b=stops[s+1]; break; }
    const u=(t-a[0])/Math.max(1e-6,b[0]-a[0]);
    for(let c2=0;c2<3;c2++) lut[i*3+c2]=Math.round(a[1][c2]+(b[1][c2]-a[1][c2])*u);
  }
  return lut;
})();
function ensureSpecBuf(){
  if(sa.spec) return;
  sa.spec=document.createElement("canvas"); sa.spec.width=W; sa.spec.height=H;
  sa.sctx=sa.spec.getContext("2d");
  sa.sctx.fillStyle="#05070a"; sa.sctx.fillRect(0,0,W,H);
  sa.colImg=sa.sctx.createImageData(1,H);
  const d=sa.colImg.data;
  for(let y=0;y<H;y++){ d[y*4]=5; d[y*4+1]=7; d[y*4+2]=10; d[y*4+3]=255; }
}
function pushSpecColumn(){
  ensureSpecBuf();
  const sp=specOf(ui.activeCh);
  const data=sa.colImg.data, floorDb=effRef()-DIVY*dbDiv(), spanD=DIVY*dbDiv();
  for(let py=0;py<H;py++){
    const db=specAtF(sp, specYToF(py));
    let t=(db-floorDb)/spanD; t=t<0?0:t>1?1:t;
    const i=(t*255)|0;
    data[py*4]=CMAP[i*3]; data[py*4+1]=CMAP[i*3+1]; data[py*4+2]=CMAP[i*3+2]; data[py*4+3]=255;
  }
  sa.sctx.drawImage(sa.spec,1,0,W-1,H,0,0,W-1,H);   // скролл на 1 пиксель влево
  sa.sctx.putImageData(sa.colImg,W-1,0);            // новая колонка справа
}
function drawSpectro(){
  ensureSpecBuf();
  ctx.drawImage(sa.spec,0,0);
  ctx.drawImage(gridT,0,0);
  ctx.font="10px monospace"; ctx.fillStyle="#8b949e";
  if(!sa.logX){ for(let j=0;j<=DIVY;j++) ctx.fillText(fmtHz(fMax()*(1-j/DIVY)), 6, Math.min(H-2,j*ppdY+11)); }
  else { const a=Math.ceil(Math.log10(fMinLog())), b=Math.floor(Math.log10(fMax()));
    for(let p=a;p<=b;p++){ const y=fToSpecY(Math.pow(10,p)); if(y>10&&y<H-2) ctx.fillText(fmtHz(Math.pow(10,p)), 6, y-2); } }
}
function drawSACorner(mode){
  ctx.font="11px monospace"; ctx.fillStyle="#8b949e";
  if(mode==="sa")
    ctx.fillText("SA  RES "+fmtHz(fsTrue()/NPTS)+"  SPAN "+fmtHz(fMax())+"  win "+SA_WINS[sa.winIdx]+(sa.logX?"  LOG":"  LIN"), 8, 14);
  else
    ctx.fillText("SPECTRO  Δf "+fmtHz(fsTrue()/NPTS)+"  t/div ≈ "+fmtS((W/DIVX)/(streamFps||14))+(sa.logX?"  LOG":"  LIN"), 8, 14);
  ctx.textAlign="right"; ctx.fillText("REF "+fmtDb(effRef())+"  "+dbDiv()+" dB/div", W-8, 14); ctx.textAlign="left";
  ctx.fillStyle=COL.ch1; ctx.fillText("CH1 "+VDIV_LABELS[cfg.vdiv1], 8, H-6);
  ctx.fillStyle=COL.ch2; ctx.textAlign="right"; ctx.fillText("CH2 "+VDIV_LABELS[cfg.vdiv2], W-8, H-6); ctx.textAlign="left";
}
function autoRef(){                              // Ref auto: подстроить верхнюю линию по пику
  if(!frame) return;
  const sp=specOf(ui.activeCh);
  let pk=-160; for(let k=2;k<NPTS/2;k++) if(sp[k]>pk) pk=sp[k];
  sa.ref=Math.max(-155,Math.min(refTop(), Math.ceil((pk+6)/dbDiv())*dbDiv()));
  $("rng-ref").value=sa.ref; updateRefLabel();
}
function saPeakDb(){
  const sp=specOf(ui.activeCh);
  let pk=-160; for(let k=2;k<NPTS/2;k++) if(sp[k]>pk) pk=sp[k];
  return pk;
}
function refTick(){                          // плавная автоподстройка REF по пику
  const target=Math.max(-155,Math.min(refTop(), Math.ceil((saPeakDb()+6)/dbDiv())*dbDiv()));
  if(Math.abs(target-sa.ref)>=dbDiv()){ sa.ref=target; $("rng-ref").value=sa.ref; updateRefLabel(); }
}
function updateRefLabel(){ $("ro-ref").textContent=fmtDb(sa.ref); }
function cursorDefaults(){
  if(ui.mode==="scope"){
    // 12.12: фиксированные TRIG±800/400 при зуме и сдвиге уезжали за край —
    // дефолт садим на видимое окно: 30% и 70% ширины
    const n0=xToN(0), n1=xToN(W);
    if(isFinite(n0)&&isFinite(n1)&&n1>n0)
      return {x1:Math.round(n0+(n1-n0)*0.30), x2:Math.round(n0+(n1-n0)*0.70), y1:190, y2:66};
    return {x1:TRIG_IDX-800, x2:TRIG_IDX+400, y1:190, y2:66};
  }
  const bx=Math.floor(NPTS/2);
  const y1 = ui.mode==="sa" ? -30 : Math.round(fMax()/4);
  const y2 = ui.mode==="sa" ? -70 : Math.round(fMax()/8);
  return {x1:Math.floor(bx*.33), x2:Math.floor(bx*.66), y1, y2};
}
function ensureCursorsVisible(){          // x-курсоры внутрь зоны видимости
  if(ui.mode!=="scope"||!frame) return;
  const n0=Math.ceil(xToN(0))+4, n1=Math.floor(xToN(W))-4;
  if(n1<=n0) return;
  const cl=v=>Math.max(n0,Math.min(n1,v));
  let moved=false;
  for(const k of ["x1","x2"]){ const v=cl(ui.cur[k]); if(v!==ui.cur[k]){ ui.cur[k]=v; moved=true; } }
  if(moved && Math.abs(ui.cur.x2-ui.cur.x1)<8){    // после клампа не склеивать в одну
    const mid=(ui.cur.x1+ui.cur.x2)/2, half=Math.max(8,(n1-n0)*0.2);
    ui.cur.x1=Math.round(Math.max(n0,mid-half));
    ui.cur.x2=Math.round(Math.min(n1,mid+half));
  }
}
function setMode(m){
  ui.mode=m;
  for(const b of $("mode").children) b.classList.toggle("on", SA_MODES[+b.dataset.i]===m);
  $("sa-sec").classList.toggle("hidden", m==="scope");
  Object.assign(ui.cur, cursorDefaults());
  sa.init=[false,false]; sa.cacheSeq=[-1,-1];
  $("chk-phosphor").disabled = (m!=="scope");
  ui.vShiftPx=0; refreshVshiftUI();   // единицы сдвига меняются с режимом — обнуляем
}

function render(){
  requestAnimationFrame(render);
  // троттлинг рендера не нужен — rAF сам по ~60fps; измерения раз в 3 кадра
  if(frame){
    const age = performance.now() - frameAt;
    $("st-fs").textContent = fmtHz(fsTrue());
    $("st-fs-mv").textContent = (frame.fsmv/1000).toFixed(3)+" / "+((frame.fsmv2??frame.fsmv)/1000).toFixed(3)+" V";
    $("st-gnd").textContent = String(frame.gnd);
    if(!$("st-age") || document.activeElement!==$("st-age")) {} // (возраст из статуса сервера)
    void age;
  }
  if(!frame){ ctx.drawImage(grid,0,0); drawCornerReadouts(); drawNoSignal(); return; }
  if(ui.mode!=="scope"){
    if(sa.autoRef && ui.frameNo%12===0) refTick();
    if(frame.seq!==sa.lastSeq){ sa.lastSeq=frame.seq; if(ui.mode==="spectro") pushSpecColumn(); }
    if(ui.mode==="sa") drawSA(); else drawSpectro();
    drawDivLabels();
    drawCursors();
    drawSACorner(ui.mode);
    ui.frameNo++;
    return;
  }
  if(ui.phosphor){ ctx.fillStyle="rgba(5,7,10,0.35)"; ctx.fillRect(0,0,W,H); }
  else ctx.drawImage(grid,0,0);
  if(ui.meas.wpos||ui.meas.wneg||ui.meas.vpp||ui.meas.freq||ui.meas.period||ui.meas.rise||ui.meas.fall){
    if(ui.frameNo%3===0) recomputeMeasurements();
  } else if(ui.frameNo%30===0) recomputeMeasurements();
  ui.frameNo++;
  if(ui.vis[0]) drawTrace(0);
  if(ui.vis[1]) drawTrace(1);
  drawMeasMarkers();
  drawTrigMarker();
  drawZeroLine();
  drawDivLabels();
  drawCursors();
  drawCornerReadouts();
}

// ---------- панель: сегментные переключатели и слайдеры ----------
function seg(elId, labels, field, opts={}){
  const el = $(elId); el.innerHTML="";
  labels.forEach((lab,i)=>{
    const b=document.createElement("button"); b.textContent=lab;
    if(opts.etsFrom && i>=opts.etsFrom){ b.title="ETS 1 GS/s — эквивалентная выборка, кадр из 16 волн по 512 Б (трасса вендора)"; }
    b.dataset.i=i;
    b.onclick=()=>{ patchCfg({[field]: i}); };
    el.appendChild(b);
  });
  return el;
}
function syncSeg(elId, value){
  for(const b of $(elId).children) b.classList.toggle("on", +b.dataset.i===value);
}
function syncPanel(){
  syncSeg("vdiv0",cfg.vdiv1); syncSeg("vdiv1",cfg.vdiv2);
  syncSeg("coup0",cfg.coup1); syncSeg("coup1",cfg.coup2);
  syncSeg("time",cfg.time);   syncSeg("trgsrc",cfg.trgsrc); syncSeg("trgedge",cfg.trgedge);
  { const m0=Math.round(5*effVPerDiv(0)*1000), m1=Math.round(5*effVPerDiv(1)*1000);
    $("pos0").min=-m0; $("pos0").max=m0; $("pos0").step=Math.max(1,Math.round(m0/500));
    $("pos0").value=Math.round(ui.posV[0]*1000);
    $("pos1").min=-m1; $("pos1").max=m1; $("pos1").step=Math.max(1,Math.round(m1/500));
    $("pos1").value=Math.round(ui.posV[1]*1000); }
  $("trglevel").value=cfg.trglevel; $("trgon").checked=cfg.trgon;
  $("ro-vdiv0").textContent=VDIV_LABELS[cfg.vdiv1]; $("ro-vdiv1").textContent=VDIV_LABELS[cfg.vdiv2];
  posField(0); posField(1);
  $("ro-time").textContent=TIME_LABELS[cfg.time]+(ui.hz>1? " (÷"+ui.hz+")": ui.hz<1? " (×"+invZoom(ui.hz)+")":"");
  trigLevelLabel();
  // зум-индикаторы и расширение диапазона сдвига при горизонтальном зуме
  setZin("ro-z0",ui.vz[0]); setZin("ro-z1",ui.vz[1]); setZin("ro-zh",ui.hz);
  refreshShiftUI(); refreshVshiftUI();
  $("eye0").classList.toggle("on",ui.vis[0]); $("eye1").classList.toggle("on",ui.vis[1]);
  document.querySelectorAll(".sec[data-ch]").forEach(s=>
    s.classList.toggle("active", +s.dataset.ch===ui.activeCh));
}

// дебаунс для слайдеров
function debounce(fn, ms){ let t=null; return (...a)=>{ clearTimeout(t); t=setTimeout(()=>fn(...a),ms); }; }
// общая отправка POS: слайдер, поле, перетаскивание трассы — все сюда
const posSave = debounce(()=>{ syncPosRegs(); patchCfg({ypos1:cfg.ypos1,ypos2:cfg.ypos2}); }, 150);

function wirePanel(){
  seg("vdiv0", VDIV_LABELS, "vdiv1"); seg("vdiv1", VDIV_LABELS, "vdiv2");
  seg("coup0", COUP_LABELS, "coup1"); seg("coup1", COUP_LABELS, "coup2");
  seg("time", TIME_LABELS, "time", {etsFrom:ETS_FROM});
  // калибровка шкалы времени по эталону: вводим известную частоту сигнала
  // на входе — поправка = f_эталон / f_измеренная, дальше все линейки,
  // курсоры и частотомер показывают настоящие время и частоту
  const frefApply=()=>{
    const f=parseFloat(($("in-fref").value||"").replace(",",".").replace(/\s+/g,""));
    const fm=ui.mvals?ui.mvals.freq:NaN;
    if(!(f>0)){ $("ro-fsc").textContent="введите Гц"; return; }
    if(!(fm>0)){ $("ro-fsc").textContent="нет сигнала"; return; }
    setFsc(f/fm); $("in-fref").value=String(f);
  };
  $("btn-fref").onclick=frefApply;
  $("in-fref").onchange=frefApply;
  $("btn-fref0").onclick=()=>setFsc(1);
  seg("trgsrc", SRC_LABELS, "trgsrc"); seg("trgedge", EDGE_LABELS, "trgedge");
  // Position: пока держим — только рисуем; в прибор уходит одно финальное
  // значение в момент отпускания (input→change у слайдера, mouseup у трассы).
  // 12.12: дебаунс 150 мс спамил apply посреди перетаскивания и заливал ph
  $("pos0").addEventListener("change",()=>patchCfg({ypos1:cfg.ypos1}));
  $("pos1").addEventListener("change",()=>patchCfg({ypos2:cfg.ypos2}));
  $("pos0").oninput=e=>{ui.posV[0]=+e.target.value/1000;posField(0);syncPosRegs();};
  $("pos1").oninput=e=>{ui.posV[1]=+e.target.value/1000;posField(1);syncPosRegs();};
  $("ro-pos0").onchange=e=>setPosFromText(e,0);
  $("ro-pos1").onchange=e=>setPosFromText(e,1);
  const lvlDeb = debounce(v=>patchCfg({trglevel:v}),150);
  $("trglevel").oninput=e=>{cfg.trglevel=+e.target.value;trigLevelLabel();lvlDeb(+e.target.value);};
  $("trgon").onchange=e=>patchCfg({trgon:e.target.checked});
  $("in-level").onchange=setLevelFromText;
  $("ro-zh").onchange=e=>zoomFromText(e,"h");
  $("ro-z0").onchange=e=>zoomFromText(e,"v0");
  $("ro-z1").onchange=e=>zoomFromText(e,"v1");
  $("eye0").onclick=()=>{ui.vis[0]=!ui.vis[0];syncPanel();};
  $("eye1").onclick=()=>{ui.vis[1]=!ui.vis[1];syncPanel();};
  for(const s of document.querySelectorAll(".sec[data-ch]"))
    s.onclick=ev=>{ if(ev.target.tagName==="BUTTON"||ev.target.tagName==="INPUT")return;
      ui.activeCh=+s.dataset.ch; syncPanel(); paintChipValues(); };
  $("rng-shift").oninput=e=>{ui.shiftN=Math.round(+e.target.value/1e6*shiftFs());refreshShiftUI();};
  $("in-shift").onchange=e=>{                     // ручной ввод: 1.5ms / 200µs / 2div
    const t=parseTime(e.target.value), fs=shiftFs(), lim=Math.max(3072, Math.round(NPTS*(1-1/ui.hz)));
    if(!isFinite(t)){ e.target.classList.add("bad"); setTimeout(()=>e.target.classList.remove("bad"),900); refreshShiftUI(); return; }
    const maxT=lim/fs; ui.shiftN=Math.round(Math.max(-maxT,Math.min(maxT,t))*fs); refreshShiftUI(); };
  $("rng-vshift").oninput=e=>{setVShiftVal(+e.target.value/1000);refreshVshiftUI();};
  $("in-vshift").onchange=e=>{                       // ручной ввод: 120mV / 0.5V / 3div
    const v = ui.mode==="scope" ? parseVoltsDiv(e.target.value) : parseDbDiv(e.target.value);
    if(!isFinite(v)){ e.target.classList.add("bad"); setTimeout(()=>e.target.classList.remove("bad"),900); refreshVshiftUI(); return; }
    setVShiftVal(v); refreshVshiftUI(); };
  $("chk-phosphor").onchange=e=>{ui.phosphor=e.target.checked;};
  $("chk-cursors").onchange=e=>{ui.cursorsOn=e.target.checked;$("cursor-readout").textContent="";
    if(e.target.checked) ensureCursorsVisible();};   // включили — курсоры в кадре
  $("chk-divlabels").onchange=e=>{ui.divLabels=e.target.checked;};
  $("btn-cursor-reset").onclick=()=>{ ui.cur=cursorDefaults(); ui.sel=null; };
  $("btn-run").onclick=()=>apiPost("/api/run");
  $("btn-stop").onclick=()=>apiPost("/api/stop");
  $("btn-single").onclick=()=>apiPost("/api/single");
  $("btn-auto").onclick=()=>doAuto(false);
  $("btn-fit").onclick=()=>doAuto(true);
  // --- цифровой зум: кнопки, колесо мыши, двойной клик (сброс), клавиши +/- ---
  $("zp0").onclick=()=>{ ui.vz[0]=zoomStep(ui.vz[0], 1); syncPanel(); };
  $("zm0").onclick=()=>{ ui.vz[0]=zoomStep(ui.vz[0],-1); syncPanel(); };
  $("zp1").onclick=()=>{ ui.vz[1]=zoomStep(ui.vz[1], 1); syncPanel(); };
  $("zm1").onclick=()=>{ ui.vz[1]=zoomStep(ui.vz[1],-1); syncPanel(); };
  $("zph").onclick=()=>{ ui.hz=zoomStep(ui.hz, 1); syncPanel(); };
  $("zmh").onclick=()=>{ ui.hz=zoomStep(ui.hz,-1); syncPanel(); };
  cv.addEventListener("wheel", ev=>{
    if(ui.mode!=="scope" || !frame) return;
    ev.preventDefault();
    const dir = ev.deltaY < 0 ? 1 : -1;
    if(ev.shiftKey) ui.vz[ui.activeCh] = zoomStep(ui.vz[ui.activeCh], dir);
    else ui.hz = zoomStep(ui.hz, dir);
    syncPanel();
  }, {passive:false});
  cv.addEventListener("dblclick", ()=>{        // двойной клик — сброс зума/пана/позиций
    ui.hz=1; ui.vz=[1,1]; ui.vPanPx=[0,0]; ui.posV=[0,0]; ui.vShiftPx=0;
    syncPosRegs(); posSave(); syncPanel();
  });
  // --- режимы и SA-панель: локальные сегменты (сервера не касаются) ---
  segLocal("mode", ["SCOPE","SA","SPECTRO"], i=>setMode(SA_MODES[i]));
  segLocal("sawin", SA_WINS, i=>{ sa.winIdx=i; sa.init=[false,false]; sa.cacheSeq=[-1,-1]; });
  segLocal("sadiv", ["5 dB","10 dB","20 dB"], i=>sa.divIdx=i);
  segLocal("sax", ["LIN f","LOG f"], i=>sa.logX=(i===1));
  segLocal("saunit", SA_UNITS, i=>{ sa.unit=i; sa.init=[false,false]; sa.cacheSeq=[-1,-1];
    if(sa.ref>refTop()){ sa.ref=refTop(); $("rng-ref").value=String(sa.ref); }
    else if(sa.autoRef) refTick();   // смена шкалы — перестроить REF под новые значения
    updateRefLabel(); });
  $("rng-ref").oninput=e=>{ sa.ref=+e.target.value; updateRefLabel();
    if(sa.autoRef){ sa.autoRef=false; $("chk-refauto").checked=false; } };
  $("btn-ref-auto").onclick=()=>{ autoRef(); };
  $("chk-refauto").onchange=e=>{ sa.autoRef=e.target.checked; if(e.target.checked) refTick(); };
  $("rng-avg").oninput=e=>{ sa.avgPct=+e.target.value; $("ro-avg").textContent=e.target.value+"%"; };
  $("in-ref").onchange=e=>{ const v=parseFloat(String(e.target.value).replace(/[^\d.+-]/g,""));
    if(!Number.isFinite(v)){ e.target.classList.add("bad"); setTimeout(()=>e.target.classList.remove("bad"),900); return; }
    sa.ref=Math.max(-160,Math.min(refTop(),v)); $("rng-ref").value=String(sa.ref);
    sa.autoRef=false; $("chk-refauto").checked=false;   // ручная установка отключает авторежим
    updateRefLabel(); e.target.value=""; };
  $("in-avg").onchange=e=>{ const v=parseFloat(String(e.target.value));
    if(!Number.isFinite(v)){ e.target.classList.add("bad"); setTimeout(()=>e.target.classList.remove("bad"),900); return; }
    sa.avgPct=Math.max(0,Math.min(95,Math.round(v))); $("rng-avg").value=String(sa.avgPct); $("ro-avg").textContent=sa.avgPct+"%"; e.target.value=""; };
  $("sa-peak").onchange=e=>sa.peak=e.target.checked;
  markOn("mode",0); markOn("sawin",sa.winIdx); markOn("sadiv",sa.divIdx);
  markOn("sax",0); markOn("saunit",0);
  updateRefLabel(); $("ro-avg").textContent=sa.avgPct+"%";
}
// сегмент, живущий только в браузере (не cfg прибора)
function segLocal(elId, labels, onSel){
  const el = $(elId); el.innerHTML="";
  labels.forEach((lab,i)=>{
    const b=document.createElement("button"); b.textContent=lab; b.dataset.i=i;
    b.onclick=()=>{ for(const x of el.children) x.classList.toggle("on", x===b); onSel(i); };
    el.appendChild(b);
  });
  return el;
}
function markOn(elId, i){
  for(const b of $(elId).children) b.classList.toggle("on", +b.dataset.i===i);
}

// ---------- Auto / Fit ----------
function fitVdivIdx(ppCounts){ // минимально подходящий V/div (размах ~6 делений)
  const needMv = ppCounts * fsmvOf(ui.activeCh) / 256 / 6; // мВ на деление
  let best = 0;
  for(let i=8;i>=0;i--) if(VDIV_MV[i] >= needMv){ best=i; break; }
  return best;
}
function doAuto(fitOnly){
  if(!frame) return;
  if(ui.mode!=="scope"){ autoRef(); return; }   // в SA/Fit — подстройка Ref по пику
  ui.hz=1; ui.vz=[1,1]; ui.vPanPx=[0,0]; ui.posV=[0,0]; ui.vShiftPx=0; syncPosRegs();   // Auto/Fit начинают с чистого вида
  recomputeMeasurements();
  const m = ui.mvals; if(!m) return;
  const patch = {};
  for(const ch of [0,1]){
    const counts = ch===0?fbuf.ch1:fbuf.ch2;
    let mn=255,mx=0; for(const c of counts){if(c<mn)mn=c;if(c>mx)mx=c;}
    patch[ch===0?"vdiv1":"vdiv2"] = fitVdivIdx(mx-mn);
  }
  const f = (ui.activeCh===0?measure(fbuf.ch1,fsTrue(),cfg.trglevel):measure(fbuf.ch2,fsTrue(),cfg.trglevel));
  if(isFinite(f.freq)&&f.freq>0){
    const target = 0.3/f.freq; // ~3 периода на 10 делений
    let bi=cfg.time, bd=Infinity;
    for(let i=0;i<ETS_FROM;i++){ const d=Math.abs(Math.log(TIME_S[i]/target)); if(d<bd){bd=d;bi=i;} }
    patch.time = bi;
  }
  if(!fitOnly){
    patch.trgon = true;
    patch.trglevel = Math.max(0,Math.min(254, Math.round((m.vmax+m.vmin)/2)));
  }
  patchCfg(patch);
}

// ---------- мышь/курсоры на канвасе ----------
function canvasPos(ev){
  const r = cv.getBoundingClientRect();
  return {x:(ev.clientX-r.left)*W/r.width, y:(ev.clientY-r.top)*H/r.height};
}
cv.addEventListener("mousedown", ev=>{
  if(!frame) return;
  const p=canvasPos(ev);
  // ближайшая видимая трасса в пределах tol px по вертикали; при равенстве —
  // активный канал; null если рядом трасс нет
  const traceAt=(tol)=>{
    if(ui.mode!=="scope"||!fbuf) return null;
    let best=null,bd=tol;
    for(let ch=0;ch<2;ch++){
      if(!ui.vis[ch]) continue;
      const cs=ch?fbuf.ch2:fbuf.ch1;
      if(!cs||!cs.length) continue;
      // трасса рисуется полосой min..max по всем отсчётам ширины пикселя —
      // и кликаем мы по видимой полосе, а не по одному отсчёту (12.12:
      // шумный CH1 «не хватался», клик уходил в скролл окна).
      const nA=Math.max(0,Math.floor(xToN(p.x-2))), nB=Math.min(cs.length-1,Math.ceil(xToN(p.x+2)));
      let lo=255,hi=0;
      for(let k=nA;k<=nB;k++){ const c=cs[k]; if(c<lo)lo=c; if(c>hi)hi=c; }
      const yTop=countsToY(hi,ch), yBot=countsToY(lo,ch);   // больше counts = выше
      const d = p.y<yTop ? yTop-p.y : (p.y>yBot ? p.y-yBot : 0);   // внутри полосы — 0
      if(d<bd-0.01||(d<bd+0.01&&ch===ui.activeCh&&best!==null)){bd=d;best=ch;}
    }
    return best;
  };
  // два режима вертикального драга (12.12, по просьбе владельца): схватил за
  // ТРАССУ — двигается только этот канал (Position); схватил за пустое место —
  // двигается ВСЁ ОКНО целиком (Vert shift: обе трассы и нулевая линия вместе).
  const beginPan=(mode,ch)=>{ ui.pan=p; ui.panMode=mode; ui.panCh=(mode==="chan"?ch:null);
                              ui.panMoved=false; cv.style.cursor="grabbing"; };
  if(!ui.cursorsOn){
    if(ui.mode==="scope"){ const th=traceAt(12); beginPan(th===null?"win":"chan",th); }
    return;
  }
  // с включёнными курсорами приоритет такой: схваченная ЛИНИЯ курсора (6 px)
  // двигает курсор; промах по курсорам, но попадание по трассе (10 px) —
  // двигает ТРАССУ (Position/панорама). Раньше любое нажатие уводило ближайший
  // курсор, и перетащить трассу на трассу при включённых курсорах было
  // невозможно (12.12, жалоба пользователя).
  const near=(a,b)=>Math.abs(a-b)<6;
  const c=ui.cur;
  const x1=xCurToPx(c.x1),x2=xCurToPx(c.x2);
  const y1=yCurToPx(c.y1),y2=yCurToPx(c.y2);
  let hit=null;
  if(near(p.x,x1)&&ui.mode!=="spectro")hit="x1"; else if(near(p.x,x2)&&ui.mode!=="spectro")hit="x2";
  else if(near(p.y,y1))hit="y1"; else if(near(p.y,y2))hit="y2";
  if(hit===null){
    const th=traceAt(10);
    if(th!==null){ beginPan("chan",th); return; }
    beginPan("win"); return;                    // пустое место — скролл всего окна
  }
  ui.sel=hit; ui.drag=hit; moveCursorTo(hit,p);
});
window.addEventListener("mousemove", ev=>{
  if(ui.drag){ moveCursorTo(ui.drag, canvasPos(ev)); return; }
  if(ui.pan && frame){
    const p=canvasPos(ev);
    const dx=p.x-ui.pan.x, dy=p.y-ui.pan.y;
    ui.pan=p;
    const sppx=effTPerDiv()*fsNom()/ppdX;         // отсчётов на пиксель
    const lim=+$("rng-shift").max;
    ui.shiftN=Math.max(-lim, Math.min(lim, Math.round(ui.shiftN - dx*sppx)));
    refreshShiftUI();
    if(ui.panMode==="win"){
      // пустое место: весь контент под рукой — vShiftPx в пикселях, экран
      // целиком; показометр Vert shift пересчитывается в единицы шкалы
      if(dy){ ui.vShiftPx=Math.max(-H,Math.min(H,ui.vShiftPx+dy)); refreshVshiftUI(); }
    } else {
      // захват за трассу: вертикаль — Position этого канала; шаг счёта от
      // экранных пикселей через effVPerDiv — цифровой зум учтён.
      const ch=ui.panCh??ui.activeCh;
      const dv=-dy*effVPerDiv(ch)/ppdY;            // вниз → трасса ниже → posV меньше
      const plim=5*effVPerDiv(ch);                 // тот же предел, что у слайдера
      ui.posV[ch]=Math.max(-plim, Math.min(plim, ui.posV[ch]+dv));
      syncPosRegs(); posField(ch);
      const sl=$("pos"+ch); if(sl) sl.value=String(Math.round(ui.posV[ch]*1000));
      if(dy) ui.panMoved=true;                     // в прибор — только финал на mouseup
    }
  }
});
window.addEventListener("mouseup", ()=>{
  if(ui.pan && ui.panMoved) posSave();             // одно значение в последний момент
  ui.drag=null; ui.pan=null; ui.panMoved=false; cv.style.cursor="";
});
// Прилипание X-курсоров к ЧИСТЫМ особенностям сигнала: пересечениям середины
// размаха (они крутые — шум их не сдвигает) и глобальным впадине/вершине
// кадра (с параболическим уточнением; у края кадра не предлагаются).
// Локальные шумы-бугорки игнорируем принципиально — иначе курсор липнет к
// дроби. Окно прилипания широкое (±250 отсчётов): поставил курсор «куда-то
// рядом» сfeatures — и попал ровно в особенность. Проверка владельца 12.12:
// на полупериоде 5 кГц 1/Δt должен показывать ~10 кГц.
function snapFeat(n){
  if(!fbuf) return n;
  const ch = ui.activeCh===0 ? fbuf.ch1 : fbuf.ch2;
  if(!ch || !ch.length) return n;
  let mn=255,mx=0;
  for(const v of ch){ if(v<mn)mn=v; if(v>mx)mx=v; }
  if(mx-mn<8) return n;                       // нет сигнала — не к чему липнуть
  const mid=(mn+mx)/2, amp=mx-mn, cand=[];
  // сглаженный профиль: шум ±2 counts не должен рождать ложные вершины
  const sm=new Float64Array(ch.length);         // скользящее среднее по 9
  { let acc=0;
    for(let i=0;i<ch.length;i++){
      acc += ch[Math.min(ch.length-1,i+4)] - (i>=9 ? ch[i-5] : ch[0]);
      sm[i] = acc/9;                             // сдвинутое на 4 — пик тот же
    } }
  const ref=(i,isMax)=>{                        // парабола по сглаженному
    if(i<4||i>ch.length-5) return null;
    const a=sm[i-1],b=sm[i],c=sm[i+1];
    if(isMax ? !(b>a&&b>=c) : !(b<a&&b<=c)) return null;
    const den=a-2*b+c; let d=den!==0?0.5*(a-c)/den:0;
    return i+Math.max(-1,Math.min(1,d));
  };
  // вершины/впадины каждой волны: экстремум сглаженного с перевесом над окном
  const WIN=Math.max(40, Math.round(ch.length/60));
  for(let i=WIN;i<ch.length-WIN;i++){
    const b=sm[i];
    if(b>=sm[i-1]&&b>=sm[i+1]){                 // кандидат-вершина
      let lo=b; for(let k=i-WIN;k<=i+WIN;k+=2) if(sm[k]<lo) lo=sm[k];
      if(b-lo>0.35*amp){ const r=ref(i,true); if(r!==null) cand.push(r); }
    } else if(b<=sm[i-1]&&b<=sm[i+1]){
      let hi=b; for(let k=i-WIN;k<=i+WIN;k+=2) if(sm[k]>hi) hi=sm[k];
      if(hi-b>0.35*amp){ const r=ref(i,false); if(r!==null) cand.push(r); }
    }
  }
  for(let j=1;j<ch.length;j++){                 // пересечения середины размаха
    if((ch[j-1]-mid)*(ch[j]-mid)<0) cand.push(j-1+(mid-ch[j-1])/(ch[j]-ch[j-1]));
  }
  let best=null, bd=251;
  for(const q of cand){ const dist=Math.abs(q-n); if(dist<bd){bd=dist;best=q;} }
  return best===null ? n : best;
}
function moveCursorTo(id,p){
  if(!id||!frame) return;
  const c=ui.cur;
  if(id[0]==="x"){ if(ui.mode==="spectro") return;   // в spectro x-курсоры неприменимы
    const v=pxToCurX(p.x);
    c[id]= ui.mode==="scope" ? snapFeat(v) : Math.max(1,Math.min(NPTS/2-1,v)); }
  else c[id]=pxToCurY(p.y);
}

// ---------- горячие клавиши ----------
document.addEventListener("keydown", ev=>{
  const tag=(ev.target.tagName||"").toLowerCase();
  if(tag==="input"||tag==="select"||tag==="textarea"){ if(ev.key==="Escape")ev.target.blur(); return; }
  const k=ev.key.toLowerCase();
  if(k==="1"){ setMode("scope"); return; }
  if(k==="2"){ setMode("sa"); return; }
  if(k==="3"){ setMode("spectro"); return; }
  if(ev.key==="+"||ev.key==="="||ev.key==="-"||ev.key==="_"){   // зум: ± горизонталь, Alt+± вертикаль активного канала
    const dir = (ev.key==="+"||ev.key==="=") ? 1 : -1;
    if(ui.mode==="scope"){
      if(ev.altKey) ui.vz[ui.activeCh]=zoomStep(ui.vz[ui.activeCh],dir);
      else ui.hz=zoomStep(ui.hz,dir);
      syncPanel();
    }
    return;
  }
  if(k==="r"){ apiPost("/api/run"); return; }
  if(k==="s"){ apiPost("/api/single"); return; }
  if(k===" "){ ev.preventDefault(); apiPost("/api/stop"); return; }
  if(k==="escape"){ ui.sel=null; return; }
  if(ev.key.startsWith("Arrow")){
    ev.preventDefault();
    const dir = ev.key==="ArrowRight"?1:ev.key==="ArrowLeft"?-1:ev.key==="ArrowUp"?1:-1;
    if(ui.cursorsOn && ui.sel){
      const step = (ev.shiftKey?16:1);
      const c=ui.cur;
      if(ui.sel[0]==="x"){
        const hi = ui.mode==="scope" ? NPTS-1 : NPTS/2-1;
        c[ui.sel]=Math.max(0,Math.min(hi,c[ui.sel]+dir*step));
      } else if(ui.mode==="scope"){
        c[ui.sel]=Math.max(0,Math.min(255,c[ui.sel]+dir*step));
      } else if(ui.mode==="sa"){                      // шаги по дБ
        c[ui.sel]=+(c[ui.sel]+dir*(ev.shiftKey?5:1)).toFixed(1);
      } else {                                        // spectro: шаг по бину частоты
        c[ui.sel]=Math.max(0,Math.round(c[ui.sel]+dir*(frame?fsNom()/NPTS:1)*(ev.shiftKey?10:1)));
      }
      return;
    }
    if(ev.shiftKey){ // V/div активного канала: ← мельче (индекс+), → крупнее
      const f = ui.activeCh===0?"vdiv1":"vdiv2";
      patchCfg({[f]: Math.max(0,Math.min(8, cfg[f] + (ev.key==="ArrowLeft"?1:-1)))});
    } else if(ev.key==="ArrowLeft"||ev.key==="ArrowRight"){
      patchCfg({time: Math.max(0,Math.min(ETS_FROM-1, cfg.time + (ev.key==="ArrowLeft"?1:-1)))});
    }
  }
});

// ---------- старт ----------
buildMeasureBar();
wirePanel();
syncPanel();
setStateChip("stopped");
wsConnect();
pollStatus(); setInterval(pollStatus, 1500);
requestAnimationFrame(render);

// ---------- снимки и запись экрана (масштабы — в кадре и в метаданных) ----------
function stamp(){ const d=new Date(),z=n=>String(n).padStart(2,"0");
  return ""+d.getFullYear()+z(d.getMonth()+1)+z(d.getDate())+"-"+z(d.getHours())+z(d.getMinutes())+z(d.getSeconds()); }
function fname(ext){ return "pcsu-"+ui.mode+"-"+stamp()+"."+ext; }
function shotMeta(){
  const m={ ts:new Date().toISOString(), mode:ui.mode,
    time_div_s:tPerDiv(), hzoom:ui.hz, eff_time_div_s:effTPerDiv(),
    shift_s:frame? ui.shiftN/fsTrue() : 0, grid_div_x:DIVX, grid_div_y:DIVY,
    vdiv_v:[VDIV_MV[cfg.vdiv1]/1000, VDIV_MV[cfg.vdiv2]/1000], vzoom:ui.vz.slice(),
    eff_vdiv_v:[effVPerDiv(0), effVPerDiv(1)], pos_v:ui.posV.slice(), pan_px:ui.vPanPx.slice(),
    trig:{on:cfg.trgon, src:["Ch1","Ch2","Ext"][cfg.trgsrc]||String(cfg.trgsrc), edge:cfg.trgedge?"rising":"falling", level_counts:cfg.trglevel},
    sa:{ref_dbuV:sa.ref, db_per_div:dbDiv(), window:SA_WINS[sa.winIdx], logx:sa.logX, unit:sa.unit?"dBFS":"dBuV", avg_pct:sa.avgPct},
    cursors:ui.cursorsOn?{dt_s:Math.abs(xToN(ui.cur.x2)-xToN(ui.cur.x1))/ fsTrue(),
      dv_v:Math.abs(yToCounts(ui.cur.y1,ui.activeCh)-yToCounts(ui.cur.y2,ui.activeCh))*voltsPerCount(ui.activeCh)}:null,
    measures:ui.mvals||null };
  if(frame) m.frame={fs_hz:frame.fs, full_scale_mv:frame.fsmv, full_scale_ch2_mv:frame.fsmv2 ?? frame.fsmv, gnd_counts:frame.gnd, seq:frame.seq};
  return m;
}
function shotLines(){
  const M=shotMeta(), f=M.frame||{};
  const ch=(i)=>"CH"+(i+1)+" "+fmtV(M.eff_vdiv_v[i])+"/div"+(M.vzoom[i]>1?" (\u00d7"+M.vzoom[i]+")":"")+"  POS "+fmtV(M.pos_v[i]);
  return [
    M.ts+"   режим "+M.mode.toUpperCase()+"   сетка "+DIVX+"\u00d7"+DIVY,
    "TIME/DIV "+fmtS(M.eff_time_div_s)+(M.hzoom>1?"  (\u00f7"+M.hzoom+")":"")+"   shift "+fmtS(M.shift_s)+"   fs "+(f.fs_hz?(f.fs_hz/1000).toFixed(1)+" kHz":"—"),
    ch(0)+"        "+ch(1)+"   GND "+(f.gnd_counts??"—")+" counts = "+fmtV((f.gnd_counts??0)*voltsPerCount(0)),
    "TRG "+M.trig.src+" "+M.trig.edge+"  level "+M.trig.level_counts+" counts"+(M.trig.on?"  TrgOn":"")+
      (M.mode!=="scope"?("   REF "+fmtDb(sa.ref)+"  "+dbDiv()+" dB/div  win "+M.sa.window):""),
    M.cursors?("CURS \u0394t "+fmtS(M.cursors.dt_s)+"   \u0394V "+fmtV(M.cursors.dv_v)):"",
  ].filter(Boolean);
}
function composeShot(){
  const FH=64, c=document.createElement("canvas"); c.width=W; c.height=H+FH;
  const g=c.getContext("2d");
  g.fillStyle="#0b0f14"; g.fillRect(0,0,W,H+FH);
  g.drawImage(cv,0,0);
  g.fillStyle="#a8bccf"; g.font="12px monospace"; g.textBaseline="top";
  shotLines().forEach((ln,i)=>g.fillText(ln, 8, H+6+i*13));
  return c;
}
const CRC_T=(()=>{const t=new Uint32Array(256);for(let n=0;n<256;n++){let c=n;for(let k=0;k<8;k++)c=c&1?0xEDB88320^(c>>>1):c>>>1;t[n]=c;}return t;})();
function crc32(b){let c=0xFFFFFFFF;for(const x of b)c=CRC_T[(c^x)&255]^(c>>>8);return (c^0xFFFFFFFF)>>>0;}
async function pngAddText(blobOrBuf, keyword, text){   // tEXt-чан перед IEND — читают exiftool/PIL
  const by=blobOrBuf instanceof Blob? new Uint8Array(await blobOrBuf.arrayBuffer()) : new Uint8Array(blobOrBuf);
  const body=new TextEncoder().encode(keyword+"\0"+text);
  const ch=new Uint8Array(12+body.length), dv=new DataView(ch.buffer);
  dv.setUint32(0,body.length); ch.set([0x74,0x45,0x58,0x74],4); ch.set(body,8);
  dv.setUint32(8+body.length, crc32(ch.subarray(4,8+body.length)));
  const at=by.length-12, out=new Uint8Array(by.length+ch.length);
  out.set(by.subarray(0,at),0); out.set(ch,at); out.set(by.subarray(at),at+ch.length);
  return out.buffer;
}
function download(blob,name){ const a=document.createElement("a");
  a.href=URL.createObjectURL(blob); a.download=name; a.click(); setTimeout(()=>URL.revokeObjectURL(a.href),4000); }
$("btn-snap").onclick=async ()=>{
  composeShot().toBlob(async b=>{ if(!b) return;
    download(new Blob([await pngAddText(b, "ScopeScale", JSON.stringify(shotMeta()))],{type:"image/png"}), fname("png")); }, "image/png");
};
let rec=null, recChunks=[];
$("btn-rec").onclick=()=>{
  if(!rec){
    const mime=["video/webm;codecs=vp9","video/webm;codecs=vp8","video/webm"].find(m=>window.MediaRecorder&&MediaRecorder.isTypeSupported(m));
    rec=new MediaRecorder(cv.captureStream(30), mime?{mimeType:mime,videoBitsPerSecond:8000000}:undefined);
    recChunks=[]; rec.ondataavailable=e=>{ if(e.data.size) recChunks.push(e.data); };
    rec.onstop=()=>{
      download(new Blob(recChunks,{type:"video/webm"}), fname("webm"));   // 13.12: scales.json убран по команде владельца — только видео
      rec=null; $("btn-rec").textContent="Rec"; $("btn-rec").classList.remove("live"); };
    rec.start(1000);
    $("btn-rec").textContent="Stop"; $("btn-rec").classList.add("live");
  } else rec.stop();
};

// ---------- Запись сигнала в CSV ----------
// Владелец 13.12: кнопка + длительность в миллисекундах; формат — две колонки
// ch1,ch2 в вольтах каждой своей шкалы ((count−gnd)·fsmv/256/1000 В), числа в
// формате 0.00000000: восемь знаков после запятой = 10 нВ, заметно тоньше
// требуемого 1 мкВ. Строки идут в порядке отсчётов кадра; шаг по времени
// между ними = 1/fs (fs виден в подвале панели и в имени не дублируется).
let csvRec=null, csvLastSeq=-1;
function csvIngest(fr){
  if(!csvRec || fr.seq===csvLastSeq) return;              // повторы кадров — мимо
  csvLastSeq=fr.seq;
  const g=fr.gnd, k1=fsmvOf(0)/256/1000, k2=fsmvOf(1)/256/1000;
  let s="";
  for(let i=0;i<NPTS && csvRec.n<csvRec.target;i++,csvRec.n++){
    let a=((fbuf.ch1[i]-g)*k1).toFixed(8), b=((fbuf.ch2[i]-g)*k2).toFixed(8);
    if(a==="-0.00000000") a="0.00000000";                 // минус у нулевого отсчёта некрасив
    if(b==="-0.00000000") b="0.00000000";
    s+=a+","+b+"\n";
  }
  csvRec.chunks.push(s);
  if(csvRec.n>=csvRec.target){ csvFinish(); return; }
  const left=(csvRec.target-csvRec.n)/(fr.fs||fsNom());
  $("btn-csvrec").textContent="Stop "+(left>=1?Math.ceil(left)+"s":(left*1000|0)+"ms");
}
function csvFinish(){
  const rec=csvRec; csvRec=null;
  $("btn-csvrec").textContent="Rec CSV"; $("btn-csvrec").classList.remove("live");
  if(!rec || !rec.n) return;
  download(new Blob(rec.chunks,{type:"text/csv"}), fname("csv"));
}
$("btn-csvrec").onclick=()=>{
  if(csvRec){ csvFinish(); return; }                      // второй клик — досрочная остановка
  const ms=Math.round(parseFloat(String($("csv-ms").value).replace(",",".")));
  if(!(ms>=1&&ms<=60000)){ const el=$("csv-ms"); el.classList.add("bad"); setTimeout(()=>el.classList.remove("bad"),900); return; }
  if(!frame){ alert("Кадры не идут — сначала запустите прибор кнопкой RUN."); return; }
  const n=Math.round(ms*(frame.fs||fsNom())/1000);
  if(n>8e6 && !confirm("Будет записано "+n.toLocaleString("ru-RU")+" строк (~"+Math.round(n*26/1048576)+" МБ). Записывать?")) return;
  apiPost("/api/run");                                    // запись со стоящего потока бессмысленна
  csvRec={chunks:[],n:0,target:n}; csvLastSeq=frame.seq;  // уже показанный кадр не повторяем
  $("btn-csvrec").textContent="Stop"; $("btn-csvrec").classList.add("live");
};

// ---------- Синхронизация экранного состояния с сервером ----------
// Канон UiState живит на сервере (ui.rs): страница забирает его GET'ом,
// изменения шлёт POST'ом; MCP-агент правит тот же самый UiState инструментом
// scope_ui. Локальные действия пользователя имеют тихое окно 1.5 с, чтобы
// свежая команда агента не затиралась эхом нашей же отправки.
const uiModes=["scope","sa","spectro"];
let uiRev=-1, uiLocal=Date.now(), uiSent="", uiApplying=false, uiTouched=false, uiPending=null;
function touchUi(){ uiLocal=Date.now(); uiTouched=true; }
for(const t of ["pointerdown","wheel","keydown","input","change"])
  document.addEventListener(t, touchUi, true);
function uiSnap(){ return {
  mode: uiModes.indexOf(ui.mode), vis:[ui.vis[0],ui.vis[1]], active_ch:ui.activeCh,
  hz:ui.hz, vz:[ui.vz[0],ui.vz[1]],
  vpan:[Math.round(ui.vPanPx[0]),Math.round(ui.vPanPx[1])],
  shift_n:Math.round(ui.shiftN),
  posv:[+ui.posV[0].toFixed(3), +ui.posV[1].toFixed(3)],
  phosphor:!!ui.phosphor, cursors_on:!!ui.cursorsOn, div_labels:!!ui.divLabels,
  cur:{xi1:Math.round(ui.cur.x1), xi2:Math.round(ui.cur.x2),
       yi1:Math.round(ui.cur.y1), yi2:Math.round(ui.cur.y2)},
  sa:{win_idx:sa.winIdx, div_idx:sa.divIdx, log_x:!!sa.logX, unit:sa.unit,
      peak:!!sa.peak, avg_pct:sa.avgPct, ref:+sa.ref.toFixed(1), auto_ref:!!sa.autoRef},
};}
function setSeg(id,idx){ const el=$(id); if(!el) return;
  for(const b of el.children) b.classList.toggle("on", +b.dataset.i===idx); }
function applyUi(d){
  uiApplying=true;
  try{
    if(typeof d.mode==="number" && uiModes[d.mode] && uiModes[d.mode]!==ui.mode) setMode(uiModes[d.mode]);
    if(Array.isArray(d.vis)){ ui.vis=[!!d.vis[0], !!d.vis[1]]; }
    if(typeof d.hz==="number"){ ui.hz=Math.max(1,Math.min(1000,+d.hz||1)); }
    if(Array.isArray(d.vz)){ ui.vz=[clampZoom(d.vz[0]), clampZoom(d.vz[1])]; }
    if(Array.isArray(d.vpan)){ ui.vPanPx=[+d.vpan[0]||0, +d.vpan[1]||0]; }
    if(Number.isFinite(d.shift_n)){ ui.shiftN=Math.round(d.shift_n); refreshShiftUI(); }
    if(Array.isArray(d.posv)){ ui.posV=[+d.posv[0]||0, +d.posv[1]||0]; syncPosRegs(); }
    if(typeof d.phosphor==="boolean"){ ui.phosphor=d.phosphor; $("chk-phosphor").checked=d.phosphor; }
    if(typeof d.cursors_on==="boolean"){ ui.cursorsOn=d.cursors_on; $("chk-cursors").checked=d.cursors_on; if(!d.cursors_on)$("cursor-readout").textContent=""; }
    if(typeof d.div_labels==="boolean"){ ui.divLabels=d.div_labels; $("chk-divlabels").checked=d.div_labels; }
    if(d.cur){ const c=d.cur;
      const zi=(v,d)=>Number.isFinite(+v)?Math.round(+v):d;
      ui.cur={x1:zi(c.xi1,ui.cur.x1), x2:zi(c.xi2,ui.cur.x2), y1:zi(c.yi1,ui.cur.y1), y2:zi(c.yi2,ui.cur.y2)};
      ui.sel=null;
    }
    if(d.sa){ const q=d.sa; let dirtyWin=false;
      if(typeof q.win_idx==="number" && q.win_idx!==sa.winIdx){ sa.winIdx=q.win_idx&3; dirtyWin=true; setSeg("sawin",sa.winIdx); }
      if(typeof q.div_idx==="number"){ sa.divIdx=Math.min(2,q.div_idx|0); setSeg("sadiv",sa.divIdx); }
      if(typeof q.log_x==="boolean"){ sa.logX=q.log_x; setSeg("sax", q.log_x?1:0); }
      if(typeof q.unit==="number" && q.unit!==sa.unit){ sa.unit=q.unit&1; setSeg("saunit",sa.unit);
        if(sa.ref>refTop()){ sa.ref=refTop(); $("rng-ref").value=String(sa.ref); }
        else if(sa.autoRef) refTick();
        updateRefLabel(); }
      if(typeof q.peak==="boolean"){ sa.peak=q.peak; $("sa-peak").checked=q.peak; }
      if(Number.isFinite(q.avg_pct)){ sa.avgPct=Math.max(0,Math.min(95,q.avg_pct|0)); $("rng-avg").value=String(sa.avgPct); $("ro-avg").textContent=sa.avgPct+"%"; }
      if(Number.isFinite(q.ref)){ sa.ref=Math.max(-160,Math.min(refTop(),+q.ref)); $("rng-ref").value=String(sa.ref); updateRefLabel(); }
      if(typeof q.auto_ref==="boolean"){ sa.autoRef=q.auto_ref; $("chk-refauto").checked=q.auto_ref; }
      if(dirtyWin){ sa.init=[false,false]; sa.cacheSeq=[-1,-1]; }
    }
    syncPanel();
    if(d.cmd==="auto") doAuto(false);
    else if(d.cmd==="fit") doAuto(true);
    else if(d.cmd==="reset_cursors"){ Object.assign(ui.cur, cursorDefaults()); ui.sel=null; }
    if(d.cmd) fetch("/api/ui",{method:"POST",headers:{"content-type":"application/json"},body:'{"cmd":null}'}).catch(()=>{});
    uiSent=JSON.stringify(uiSnap());   // не отправлять эхом то, что только что приняли
  } finally { uiApplying=false; }
}
function clampZoom(v){ v=+v||1; return Math.max(1,Math.min(1000,v)); }
async function uiPull(){
  try{
    const r=await fetch("/api/ui"); if(!r.ok) return;
    const d=await r.json();
    if(d.rev!==uiRev){ uiRev=d.rev; uiPending=d; }
    // патч, пришедший во время тихого окна, не выбрасываем — применяем,
    // как только пользователь угомонится
    if(uiPending && Date.now()-uiLocal>1500 && !uiApplying){
      const p=uiPending; uiPending=null; applyUi(p); }
  }catch(e){/* сервер моргнул */}
}
async function uiPush(){
  // до первого касания пользователя страница — ведомая: серверный UiState
  // авторитетен (его мог поменять MCP-агент), свой дефолт не навязываем
  if(uiApplying || !uiTouched) return;
  const s=JSON.stringify(uiSnap());
  if(s===uiSent) return;
  uiSent=s;
  try{ const r=await fetch("/api/ui",{method:"POST",headers:{"content-type":"application/json"},body:s});
    if(r.ok){ const d=await r.json(); uiRev=d.rev; } }
  catch(e){ uiSent=""; }
}
setInterval(uiPull, 600);
setInterval(uiPush, 800);
uiPull();
