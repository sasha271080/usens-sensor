/* ==========================================================================
   ВЕРСИЯ ПАНЕЛИ 2.92     2026-12-15      CSV: lat_set,lat_meas,lat_dm,lat_trip,lat_cnt — снимок защёлки перелёта из кадра lt (usens46)

   1.0  базовая панель: телеметрия, команды, TCP-мост, PG-пинг
   1.1  два графика — обороты и ток, выбор серий, пауза, окно 60 с
   1.2  разомкнутый контур, тяговый режим, зоны ПИД, терминал, CSV-лог
   1.3  легенды под полями, русские названия, кнопка O-кадров убрана
   1.4  CL/CN в амперах, подтверждение режима 2, поля RL/RH
   1.5  мощность на двигателе и колонка p_w в CSV
   1.6  TM и TF в амперах с дробными значениями (прошивка ждёт отсчёты АЦП)
   1.7  в легендах диапазоны и направление влияния каждого параметра
   1.8  кнопка «Разблокировать» (UL): после подачи питания выход заперт
   1.9  в CSV пишутся действующие настройки (фильтры, пороги, коэффициенты)
   2.0  в CSV добавлены состояние регулятора и диагностика энкодера
   2.1  домашняя сеть akado_9 (AP+STA) и статус STA в шапке
   2.2  нелинейный CP контура тока: включение NC и порог NT, множитель NM
   2.3  статический IP 192.168.0.150; слайдер задатчика не шлёт сам
   2.4  слайдер шлёт по отпусканию без прокрутки; NC/NT/NM в Flash
   2.5  слайдер не дёргается назад, пока идёт рампа к заданию
   2.6  слайдер шлёт задание только при перетаскивании (колесо — нет)
   2.7  задание ставит только кнопка «Задать»; в диагностике видно RV
   2.8  в диагностике журнал последних команд (кто шлёт RV)
   2.9  журнал команд пишется в CSV (последняя колонка cmd)
   2.10 в журнал попадают и команды TCP-моста (префикс T:)
   2.11 в CSV пишется uptime ESP (колонка up) — видно перезагрузки
   2.12 в CSV пишется on_sw (флаг «пуск») — видно, откуда сброс контура
   2.13 в CSV пишется kl — последние принятые STM32 строки
   2.14 в CSV пишутся tg (target) и rmp (ramp) — видно, кто сбросил
   2.15 в CSV пишутся rs (причина сброса) и rn (счётчик сбросов)
   2.16 в CSV пишется ht — счётчик срывов BKIN (компаратор шунта)
   2.17 тумблер аппаратной защиты (HW) и маскировка ложных срывов
   2.18 строка «задание тока»: видно, что задаёт PA3 в тяге
   2.19 CORS для /api/cmd: локальный HTML-клиент может слать команды
   2.20 Expose-Headers X-Stm/X-Frame-Age и CORS для /api/zones
   2.21 в кадр добавлен PA3 (ручка момента, поле tqp) и в CSV колонка tqp
   2.22 авторазблокировка по времени (AD) и LED только под аварию
   2.23 повтор команд при слабом Wi-Fi и защита полей от отката
   2.24 графики рисуются только при работающем моторе
   2.25 ползунок не перебивается кадром; кнопка «Перейти на ползунок»
   2.26 яркая салатовая подсветка нажатых/активных кнопок
   2.27 лицевая панель для телефона на «/», полная с настройками — на /full
        предел скважности DL (0..90 %) с подсветкой полосы ШИМ
        журнал аварий: команда EL, /api/tlog, таблица в панели
   2.28 бездатчиковая ветка: оценка оборотов по модели U = I·R + kФ·ω
        (поле west), таблица потока и автопоправка по энкодеру (ksc),
        выбор источника скорости контура SP0/SP1/SP2 и кнопки в панели,
        калибровочные средние uav/iav/wav/st, защиты по энкодеру
        отделены от контура скорости

   2.67 2026-12-12 в «Ток и ШИМ» кнопки «U с датчика»/«U по формуле» (UO0/UO1);
        команда UO добавлена в белый список — раньше панель её не пропускала,
        поэтому UO0 из терминала панели не доходил до платы.
   2.66 2026-12-12 в карточке «Электрика» четыре строки про напряжение:
        «формула», «датчик» (с признаком живости uok2), «расхождение»
        в вольтах и процентах и «источник U для модели» (датчик/формула,
        по uval) — видно, что датчик работает и что взял алгоритм.
   2.65 2026-12-12 в белом списке UK<промилле> и UH<дВ> — датчик напряжения
        в модели (UK) и потолок по измеренному U (UH). Панель их принимает
        строкой в терминале; блока в интерфейсе пока нет.
   2.64 2026-12-12 в «Состоянии» две строки: прошивка STM32 (кадр, mfw) и
        прошивка ESP8266 (/api/info, fw); поле TC в «Тяговом» больше не
        обрезает последнюю цифру (стрелки-счётчики убраны, форма в 3
        колонки); команды из окошечек уходят очередью по одной, а после
        «Применить» панель сверяет результат с кадром и один раз повторяет
        то, что плата не приняла (журнал: → / ↻ / ✕).
   2.63 2026-12-11 retry2: успех — 150 мс устойчивого движения и свежие периоды энкодера; srsn/srtm.
   2.62 2026-12-11 TRIP_STALL=12 «останов SP1»; одна попытка восстановления.
2.61 2026-12-11 диагностика SP1: mfw/stall/stblk/stms/sthits/soft/ecnt/sps; кадр 1400;
CSV-шапка/строка синхронизированы.
2.60 /api/data отдаёт кадр через sendContent без копии в String;
        в /cal предел rows снижен до 20000, как в главном CSV.
   2.59 в телеметрию и CSV добавлен thi — таймер I²t-защиты (0..1000).
   2.58 на главной и полной панели — индикатор температуры обмотки (оценка
        тепловой модели): °C, полоса до 150 °C, R обмотки и потери.
   2.57 доверие датчику напряжения: сброс только по выключению инвертора,
        набор — с 3 % скважности или на ходу; в телеметрию добавлено uval.
   2.56 пределы KP/KI/KD и зон P/I/D — 0..10000 (было 5000): на 370 Вт
        P упирался в потолок и не отрабатывал просадку. Контур тока (CP/CI)
        и форсаж (BT) остались 0..5000.
   2.55 строгий разбор ML (11 полей по ≤7 цифр), контрольные точки AT — середины пар, ML только при снятом выходе; буферы 128.`r`n   2.54 модель SP1 переносима: MD — скачать (поле mdl в отчёте), ML<i,k,...,R>
        — записать (точки тока, kФ, R), MX — стереть; /cal хранит модели
        браузера под именем (370 Вт и мясорубка) без перезаписи настроек.
   2.53 тепло: доля до 150 °C (thp), флаг «горячо» (thf), прогноз времени (tht).
   2.52 в CSV th (0.1 °C), rr (мОм), pl (Вт потерь); на /cal температура обмотки.
   2.51 Serial.setTimeout(5) — readBytes не подвешивает loop() на секунду; gapNow в /api/info.
   2.50 точка доступа на канале 11 (канал 1 забит соседями и Bluetooth).
   2.49 опрос панели 200–300 мс (100 мс убран), в /api/info brx и hreq, таймаут кадра и в uartPump.
   2.48 /api/info: rst — причина последнего сброса ESP.`r`n   2.47 таймаут разбора: кадр без закрывающей скобки бросается через 400 мс.
   2.46 Wi-Fi-кадры 5 Гц вместо 10; в /api/info поле gap — максимальный разрыв, мс.
   2.45 линия STM-ESP 230400 вместо 460800: при Wi-Fi UART ESP терял пачки кадров.
   2.44 на /cal видны напряжение (В), uraw и uok2, кнопки UZ и US.
   2.43 в CSV добавлена колонка uok2 (достоверность датчика напряжения) после uraw.
   2.42 датчик напряжения AMC1311: калибровка UZ/US в белом списке,
        в CSV колонки umv (В) и uraw (отсчёты) после mcf.
   2.41 ZP — рабочая точка зон в белом списке; в CSV профиль и база зон
        (mk/mi/md/bk/bki/bkd/mcf) после kdu.
   2.40 MT0/MT1 — выбор таблицы kФ в панели и в белом списке WiFi.
   2.39 поля «Модель» предзаполнены 400/100/0 (как в прошивке).
   2.38 MK/MI/MD/MF/MR/MQ в белом списке WiFi и поля «Модель» в панели.
   2.37 отдельная страница /cal: крупные цифры, кнопки оборотов, CSV.
   2.36 в статусе калибровки виден фактический ток.
   2.35 AS показывает результат записи (sok в телеметрии).
   2.34 главная панель восстановлена; AR показывает только свежий отчёт (X-Cal-Age).
   2.33 AP_PASS/STA_SSID вынесены из публичной копии; AR ждёт свежий отчёт.
   2.32 раздел «Автонастройка»: AT/AX/AR/AS из панели, статус и отчёт AR.
   Открыли файл в Arduino IDE и в шапке видите 2.72 — версия свежая.
   Номер дублируется в панели: строка «диагностика» и /api/info (поле fw).
   ========================================================================== */

/**
  ******************************************************************************
  *  esp8266_ap_dashboard.ino
  *  Wi-Fi панель для контроллера коллекторного двигателя на STM32F103C8T6.
  *
  *  ПЛАТА: Wemos D1 mini (ESP8266EX, 4 МБ flash)
  *  ЯДРО: "esp8266 by ESP8266 Community" 3.x
  *  ПЛАТА В IDE: LOLIN(WEMOS) D1 R2 & mini
  *
  *  ЧТО ДЕЛАЕТ
  *    1. Поднимает точку доступа (или AP+STA, если вписать домашнюю сеть).
  *    2. Отдаёт веб-панель на http://192.168.4.1/ — телеметрия и команды.
  *    3. Держит «прозрачный» TCP-сервер на порту 23 — сырой мост UART <-> TCP
  *       для Serial Studio / Node-RED / com0com + pid_tuner.py.
  *    4. Раз в секунду шлёт на STM32 "PG" — иначе при виртуальном задатчике
  *       оборотов прошивка сработает по TRIP_COMM через 5 с без команд.
  *
  *  СВЯЗЬ С STM32 (USART3, см. Core/Src/mc_wifi.c):
  *      STM32 PB10 (TX) ----> D1 mini D7 / GPIO13 (RX)
  *      STM32 PB11 (RX) <---- D1 mini D8 / GPIO15 (TX)
  *      STM32 GND       ----  D1 mini GND        (обязательно)
  *      Питание модуля  — только 5V (VIN), не 3.3V Blue Pill.
  *
  *  ПОЧЕМУ swap(): штатные GPIO1/GPIO3 заняты загрузчиком и отладочным
  *  выводом (74880 бод). swap() переводит UART0 на GPIO13/GPIO15, и мусор
  *  при старте в STM32 не уходит.
  *
  *  ПРО СКОРОСТЬ 460800. Это не «с запасом»: кадр до 712 байт каждые 100 мс.
  *  ESP8266 тянет 460800, но буфер приёма по умолчанию 256 байт — его
  *  сносит за 5 мс. Поэтому RX_BUFFER_SIZE = 4096 (запас ~89 мс) и приём
  *  вычитывается дважды за оборот loop(). Если линия всё равно сыпет
  *  ошибками — уменьшите WIFI_BAUD в mc_wifi.h и LINK_BAUD здесь до 230400
  *  (7 КБ/с влезает с двойным запасом).
  *
  *  ЧЕГО СКЕТЧ НЕ ДЕЛАЕТ: не разбирает телеметрию в структуру и не хранит
  *  историю на сервере. Последний целый JSON-кадр отдаётся как есть
  *  (/api/data), график строит браузер. Меньше кода на ESP — меньше
  *  поводов потерять байты на 460800.
  ******************************************************************************
  */

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <ESP8266mDNS.h>
#include <string.h>

/* ==========================================================================
 *  НАСТРОЙКИ
 * ========================================================================== */

#define FW_VERSION      "2.92-sens"

/* Должно совпадать с WIFI_BAUD в Core/Inc/mc_wifi.h */
#define LINK_BAUD       230400u

/* Буфер приёма UART. 4096 байт = 89 мс при 460800. Открытие страницы панели
   (~20 КБ) на медленном клиенте этот запас может съесть: тогда пара кадров
   теряется, панель догоняет на следующем. Видно по fps в /api/info. */
#define RX_BUFFER_SIZE  4096

/* Максимальный кадр. В прошивке sbuf = 1024 байта, берём с запасом. */
#define FRAME_MAX       1440

#define HTTP_PORT       80
#define BRIDGE_PORT     23

/* Пинг живости для TRIP_COMM (в прошивке таймаут 5 с). */
#define PING_PERIOD_MS  1000u

/* Панель считается «живой», если браузер опрашивал данные не дольше этого. */
#define POLL_ALIVE_MS   3000u

/* Кадр старше — показываем «нет данных». */
#define STALE_MS        1500u

/* Отсчётов АЦП на 1 А. Должно совпадать с I_CNT_PER_A в Core/Inc/mc.h
   (шунт 0.082 Ом, ACPL-C790 x8.2, Vref 3.3 В, 12 бит -> 834 отсчёта).
   Это значение по умолчанию: в панели его можно пересчитать под свой шунт,
   результат хранится в localStorage браузера. */
static const float I_CNT_PER_A = 834.0f;

/* --- Точка доступа. Пароль короче 8 символов ESP8266 не примет. --- */
#define AP_CH 11u                /* канал точки доступа: 1 обычно забит соседями */
static const char AP_SSID[] = "MotorCtrl";static const char AP_PASS[] = "";   /* впишите свой: пусто = открытая точка доступа */

/* --- Домашняя сеть. Пусто = работать только точкой доступа.
       Заполнено = AP+STA, панель доступна и по 192.168.4.1, и по IP роутера.
       ВПИШИТЕ ПАРОЛЬ ниже: без него модуль поднимется точкой доступа, но к
       роутеру не подключится, и в панели будет «STA нет связи». --- */
static const char STA_SSID[] = "";   /* имя домашней сети */
static const char STA_PASS[] = "";

/* --- Статический IP в домашней сети: адрес панели не меняется от DHCP.
       Шлюз и маска должны совпадать с вашей сетью; адрес брать вне пула
       DHCP роутера (например, 150 при пуле 100..199). --- */
static const char STA_IP[]   = "192.168.0.150";
static const char STA_GW[]   = "192.168.0.1";
static const char STA_MASK[] = "255.255.255.0";

/* ==========================================================================
 *  ГЛОБАЛЬНЫЕ ОБЪЕКТЫ И БУФЕРЫ
 * ========================================================================== */

static ESP8266WebServer web(HTTP_PORT);
static WiFiServer        bridge(BRIDGE_PORT);
static WiFiClient        bridgeCli;

static bool     staMode   = false;
static bool     mdnsReady = false;

/* --- последний целый JSON-кадр от STM32 --- */
static char     lastFrame[FRAME_MAX];
static uint16_t lastLen     = 0;
static uint32_t lastFrameMs = 0;

/* --- таблица зон: приходит отдельной строкой на ZD, а не телеметрией --- */
static char     zoneFrame[FRAME_MAX];
static uint16_t zoneLen = 0;
static uint32_t zoneMs  = 0;

/* --- журнал аварий: отдельная строка на EL, тоже не телеметрия --- */
static char     tlogFrame[FRAME_MAX];
static uint16_t tlogLen = 0;
static uint32_t tlogMs  = 0;

/* --- отчёт автонастройки AR: {"cal":{...}} — отдельно от телеметрии --- */
static char     calFrame[FRAME_MAX];
static uint16_t calLen = 0;
static uint32_t calMs  = 0;

/* --- сборка кадра из потока --- */
static char     fbuf[FRAME_MAX];
static uint16_t flen  = 0;
static uint8_t  depth = 0;
static uint32_t frameStartMs = 0;   /* когда начался текущий кадр, мс */

/* --- буфер моста: копим строку, отдаём в TCP целиком --- */
static uint8_t  stage[FRAME_MAX];
static uint16_t stageLen = 0;

/* --- буфер команд из TCP: даёт работать командам без '\n' (тюнер шлёт 'j') --- */
static uint8_t  tcpBuf[96];
static uint8_t  tcpLen    = 0;
static uint32_t tcpLastMs = 0;

/* --- счётчики --- */
static uint32_t framesOk     = 0;
static uint32_t framesBad    = 0;
static uint32_t bridgeDrops  = 0;
static uint32_t bridgeBytes  = 0;
static uint32_t cmdsSent     = 0;
static uint32_t lastPollMs   = 0;

/* --- журнал последних команд: видно, что именно ушло в STM32 и когда --- */
static char     cmdLog[6][24];
static uint32_t cmdLogMs[6];
static uint8_t  cmdLogPos = 0;
static uint32_t lastPingMs   = 0;
static uint32_t fpsMark      = 0;
static uint32_t fpsCount     = 0;
static uint32_t frameGapMax  = 0;   /* максимальный разрыв между кадрами, мс */
static uint32_t frameGapNow  = 0;   /* текущий разрыв, мс (считается в /api/info) */
static uint32_t bytesRx      = 0;   /* принято байт по UART */
static uint32_t httpReq      = 0;   /* обслужено запросов /api/data */
static uint32_t fpsVal       = 0;

/* Кадр считается свежим, если он не старше STALE_MS. Устаревший кадр панель
   всё равно получает (чтобы показать последние значения), но с пометкой
   X-Stm: stale — и браузер гасит цифры и не тянет график дальше. */
static bool frameFresh()
{
  return (lastLen > 0) && ((millis() - lastFrameMs) <= STALE_MS);
}

/* ==========================================================================
 *  ВЕБ-ПАНЕЛЬ (в flash, ОЗУ не занимает)
 * ========================================================================== */

/* ==========================================================================
 *  ГЛАВНАЯ (ЛИЦЕВАЯ) ПАНЕЛЬ ДЛЯ ТЕЛЕФОНА
 *  Только самое нужное: обороты, задание, ток, ШИМ, состояние и кнопки
 *  управления. Всё детальное — за ссылкой на /full.
 * ========================================================================== */

static const char PAGE_MAIN[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="ru">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Привод — панель · бездатчиковый</title>
<style>
:root{--bg:#0b0f14;--card:#121821;--line:#23303f;--tx:#e6edf3;--dim:#8ea0b5;
      --ok:#22c55e;--warn:#eab308;--bad:#ef4444;--acc:#3b82f6}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;background:var(--bg);color:var(--tx);font:15px/1.35 system-ui,'Segoe UI',Roboto,sans-serif;padding:10px 10px 26px}
h1{font-size:15px;margin:0 0 8px;font-weight:600;color:var(--dim);letter-spacing:.08em}
.rpm{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:10px 14px 12px;text-align:center}
.rpm b{display:block;font-size:46px;line-height:1.05;font-variant-numeric:tabular-nums}
.rpm span{color:var(--dim);font-size:13px}
.btns{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin:10px 0}
button{border:0;border-radius:12px;padding:15px 8px;font:600 15px system-ui;color:#fff;background:#26303c}
button:active{filter:brightness(1.25)}
button.pri{background:var(--acc)}
button.ok{background:var(--ok)}
button.bad{background:var(--bad)}
button.warn{background:#b45309}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:10px 12px;margin:8px 0}
.row{display:flex;justify-content:space-between;gap:10px;font-size:14px;padding:2px 0}
.row b{font-variant-numeric:tabular-nums;font-weight:600}
.bar{height:10px;border-radius:6px;background:#0d1218;border:1px solid var(--line);overflow:hidden;margin-top:6px}
.bar i{display:block;height:100%;width:0;background:var(--acc);transition:width .15s}
.bar i.warn{background:var(--warn)}
.bar i.bad{background:var(--bad)}
input[type=range]{width:100%;margin:10px 0 6px}
.hint{color:var(--dim);font-size:12px;margin:6px 0 0}
a{color:var(--acc);text-decoration:none}
</style>
</head>
<body>

<h1>ПРИВОД · БЕЗДАТЧИКОВЫЙ</h1>
<p class="hint" id="espIp" style="margin:-2px 0 8px">—</p>

<div class="rpm"><b id="rpm">—</b><span>задание <b id="set">—</b> об/мин</span></div>

<div class="btns">
  <button class="ok" data-c="ON">ПУСК</button>
  <button class="bad" data-c="OF">СТОП</button>
  <button class="pri" data-c="UL1">РАЗБЛОКИРОВАТЬ</button>
  <button class="warn" data-c="UL0">ЗАБЛОКИРОВАТЬ</button>
  <button class="bad" data-c="RS" style="grid-column:1/-1">СБРОС АВАРИИ</button>
</div>

<div class="card">
  <div class="row"><span>ток</span><b><span id="curA">—</span> / <span id="clA">—</span> А</b></div>
  <div class="bar"><i id="iBar"></i></div>
  <div class="row" style="margin-top:10px"><span>заполнение ШИМ</span><b><span id="duty">—</span> %</b></div>
  <div class="bar"><i id="dBar"></i></div>
</div>

<div class="card">
  <div class="row"><span>ток RMS</span><b id="rmsA">—</b></div>
  <div class="row"><span>задание тока</span><b id="irefA">—</b></div>
  <div class="row"><span>порог с PA3</span><b id="tqA">—</b></div>
  <div class="bar" style="margin-top:2px"><i id="tqBar"></i></div>
  <div class="row"><span>напряжение двигателя</span><b id="mvV">—</b></div>
  <div class="row"><span>P расчётная (mv × Iср)</span><b id="pW">—</b></div>
  <div class="row"><span>P оценка (umv × Iср)</span><b id="pTermW">—</b></div>
</div>

<div class="card">
  <div class="row"><span>температура обмотки (оценка)</span><b><span id="thC">—</span> °C</b></div>
  <div class="bar"><i id="thBar"></i></div>
  <div class="row"><span>до 150 °C</span><b><span id="thPct">—</span> %</b></div>
</div>

<div class="card">
  <div class="row"><span>состояние</span><b id="st">—</b></div>
  <div class="row"><span>авария</span><b id="trip">—</b></div>
</div>

<div class="card">
  <div class="row"><span>задание с ползунка</span><b><span id="rvVal">—</span> об/мин</b></div>
  <input type="range" id="rv" min="30" max="6000" step="10" value="1000">
  <p class="hint">«Задать» отправляет RV — привод переходит на ползунок. «На потенциометр» возвращает управление PA2.</p>
</div>

<p style="text-align:center;margin:16px 0 0"><a href="/full">Полная панель и настройки →</a></p>

<script>
var IC=834;
var TRIP={1:'перегрузка',2:'пик тока',3:'тепловая',4:'энкодер',5:'разнос',6:'стоянка под током',7:'датчик тока',8:'обрыв якоря',9:'связь',10:'watchdog',11:'аппаратная',12:'останов SP1'};
function $(id){return document.getElementById(id)}
function fmt(v,d){return (v===undefined||v===null||isNaN(v))?'—':Number(v).toFixed(d)}
function bar(id,p){var e=$(id);e.style.width=Math.max(0,Math.min(100,p))+'%';e.className=p>95?'bad':(p>75?'warn':'');}
async function cmd(c){try{await fetch('/api/cmd?c='+encodeURIComponent(c),{cache:'no-store'});}catch(e){}}
var bs=document.querySelectorAll('button[data-c]');
for(var i=0;i<bs.length;i++){bs[i].onclick=function(){cmd(this.getAttribute('data-c'))}}
function rvSend(){ window.rvLockT=Date.now(); cmd('RV'+$('rv').value); }
$('rvGo').onclick=rvSend;
$('rvMode').onclick=rvSend;
/* Пока палец на ползунке и 2,5 с после, кадр телеметрии его не перебивает.
   Без этого значение откатывалось к заданию мгновенно, и «Задать» нажать
   не успевали — на полной панели такая защита есть, здесь её не было. */
$('rv').addEventListener('pointerdown',function(){ window.rvLockT=Date.now(); });
$('rv').addEventListener('input',function(){ window.rvLockT=Date.now(); $('rvVal').textContent=this.value; });

async function tick(){
  try{
    var r=await fetch('/api/data?t='+Date.now(),{cache:'no-store'});
    var j=await r.json();
    if(j&&j.rpm!==undefined){
      $('rpm').textContent=j.rpm;
      $('set').textContent=j.rpm_set;
      var clA=((j.cls!==undefined?j.cls:j.cl)||0)/IC, curA=(j.cur||0)/IC, rmsA=(j.rms||0)/IC;
      $('curA').textContent=fmt(curA,2);
      $('clA').textContent=fmt(clA,2);
      bar('iBar', clA>0?curA/clA*100:0);
      $('duty').textContent=fmt((j.duty||0)/10,1);
      var dlm=j.dl||0;
      bar('dBar', dlm>0?((j.duty||0)/(dlm*10)*100):((j.duty||0)/9));
      $('rmsA').textContent=fmt(rmsA,2)+' А';
      $('irefA').textContent=fmt((j.iref||0)/IC,2)+' А';
      /* ПА3 задаёт ток напрямую (в тяге — уставку, в оборотах — предел).
         Показываем в амперах и полосой относительно порога CL. */
      var tqA=(j.tqp||0)/IC;
      $('tqA').textContent=fmt(tqA,2)+' А'+(clA>0?(' / '+fmt(clA,2)):'');
      bar('tqBar', clA>0?tqA/clA*100:0);
      $('mvV').textContent=fmt(j.mv,0)+' В';
      $('pW').textContent=fmt((j.mv||0)*curA,0)+' Вт';
      $('pTermW').textContent=(j.umv!==undefined)?fmt((j.umv/1000)*curA,1)+' Вт':'—';
      var thC=(j.th!==undefined?j.th/10:null);
      $('thC').textContent=thC===null?'—':fmt(thC,1);
      var thp=(j.thp!==undefined?j.thp/10:0);
      bar('thBar', thp);
      $('thPct').textContent=thp?thp.toFixed(0)+' %':'—';
      $('thC').style.color=thC>=130?'var(--bad)':(thC>=90?'var(--warn)':'');
      $('st').textContent=j.on?'ВКЛ':'ВЫКЛ';
      $('st').style.color=j.on?'var(--ok)':'var(--dim)';
      $('trip').textContent=j.trip?(TRIP[j.trip]||('код '+j.trip)):'нет';
      $('trip').style.color=j.trip?'var(--bad)':'var(--ok)';
      /* Ползунок не трогаем, пока его двигают и 2,5 с после: иначе кадр
         откатывал его к текущему заданию и «Задать» не успеть. */
      if(document.activeElement!==$('rv') && (Date.now()-(window.rvLockT||0))>2500)
        $('rv').value=j.rpm_set;
      $('rvVal').textContent=$('rv').value;
    }
  }catch(e){}
  setTimeout(tick,200);
}
tick();

/* Адрес модуля в текущей сети: когда сидишь на его точке доступа,
   сразу видно, куда подключаться из домашней сети. */
async function info(){
  try{
    var r=await fetch('/api/info?t='+Date.now(),{cache:'no-store'});
    var j=await r.json();
    $('espIp').textContent='ESP '+(j.ip||'—')+' · '+(j.mode||'')+
      (j.sta?' · роутер есть':' · только точка доступа');
  }catch(e){}
  setTimeout(info,10000);
}
info();
</script>
</body></html>)HTML";

static const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="ru">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Мотор — панель · бездатчиковый</title>
<style>
:root{--bg:#0e1116;--card:#161b23;--line:#232c39;--txt:#e6edf6;--dim:#8b98a9;--acc:#39d3a4;--warn:#f2b73c;--bad:#ee5b5b}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--txt);font:14px/1.45 system-ui,"Segoe UI",Roboto,sans-serif}
.wrap{max-width:1150px;margin:0 auto;padding:14px}
h1{font-size:18px;margin:0 0 2px;font-weight:650}
.sub{color:var(--dim);font-size:12px;font-weight:400;margin-left:6px}
.chips{display:flex;gap:8px;flex-wrap:wrap;margin:10px 0 14px}
.chip{padding:4px 10px;border-radius:20px;background:#1b222c;border:1px solid var(--line);font-size:12px;color:var(--dim)}
.chip.ok{color:#08130f;background:var(--acc);border-color:var(--acc);font-weight:600}
.chip.bad{color:#fff;background:var(--bad);border-color:var(--bad);font-weight:600}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(255px,1fr));gap:12px}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px 14px;min-width:0}
.card h2{font-size:11px;letter-spacing:.09em;text-transform:uppercase;color:var(--dim);margin:0 0 10px;font-weight:600}
.big{font-size:38px;font-weight:700;line-height:1.05;font-variant-numeric:tabular-nums}
.big small{font-size:13px;color:var(--dim);font-weight:400;margin-left:4px}
.row{display:flex;justify-content:space-between;gap:8px;flex-wrap:wrap;font-size:13px;margin-top:6px;color:var(--dim)}
.row b{color:var(--txt);font-variant-numeric:tabular-nums;font-weight:600;min-width:0;overflow-wrap:anywhere;text-align:right}
b.v-ok{color:var(--acc)} b.v-bad{color:var(--bad)} b.v-warn{color:var(--warn)}
.bar{height:8px;border-radius:6px;background:#0d1218;overflow:hidden;margin-top:6px;border:1px solid var(--line)}
.bar i{display:block;height:100%;width:0;background:var(--acc);transition:width .2s}
.bar i.warn{background:var(--warn)}
.bar i.bad{background:var(--bad)}
button{font:inherit;color:var(--txt);background:#1d2530;border:1px solid var(--line);border-radius:9px;padding:8px 10px;cursor:pointer}
button:hover{border-color:#3a4757}
button:active{transform:translateY(1px)}
button.pri{background:var(--acc);color:#08130f;border-color:var(--acc);font-weight:600}
button.dng{background:#3a1d1d;border-color:#5a2a2a;color:#ffb3b3}
.btns{display:flex;gap:8px;flex-wrap:wrap}
.seg{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-top:6px}
.seg button{padding:8px 4px}
.seg button.on{background:#20313a;border-color:var(--acc);color:var(--acc);font-weight:600;box-shadow:0 0 0 2px var(--acc) inset,0 0 10px rgba(57,211,164,.45)}
button:active{box-shadow:0 0 0 2px var(--acc) inset}
label.f{display:flex;flex-direction:column;gap:4px;font-size:11px;color:var(--dim)}
label.f .cmd{font-size:10px;color:#5f6b7a;letter-spacing:.04em;margin-left:4px}
input[type=number],input[type=range]{font:inherit;background:#0d1218;border:1px solid var(--line);border-radius:8px;color:var(--txt);padding:6px 7px;width:100%;min-width:0}
/* Стрелки-счётчики съедали 16 px ширины поля: в узкой карточке последняя
   цифра значения (1500 у TC) упиралась в них и обрезалась. Значения здесь
   набирают с клавиатуры, стрелки только мешают. */
input[type=number]{-moz-appearance:textfield;appearance:textfield}
input[type=number]::-webkit-outer-spin-button,
input[type=number]::-webkit-inner-spin-button{-webkit-appearance:none;margin:0}
input[type=range]{padding:0;height:28px}
.form{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:8px}
.form .f{justify-content:flex-end}
.form4{grid-template-columns:repeat(4,1fr)}
@media (max-width:560px){.form{grid-template-columns:repeat(2,1fr)}.form4{grid-template-columns:repeat(2,1fr)}}
.tgl{display:flex;justify-content:space-between;align-items:center;padding:7px 0;border-bottom:1px dashed #202836;font-size:13px}
.tgl:last-child{border-bottom:0}
.sw{position:relative;width:41px;height:23px;flex:0 0 auto}
.sw input{position:absolute;opacity:0;width:100%;height:100%;margin:0;cursor:pointer}
.sw span{position:absolute;inset:0;background:#2a3340;border-radius:20px;transition:.15s}
.sw span:before{content:"";position:absolute;width:17px;height:17px;left:3px;top:3px;background:#8b98a9;border-radius:50%;transition:.15s}
.sw input:checked+span{background:var(--acc)}
.sw input:checked+span:before{transform:translateX(18px);background:#08130f}
details{margin-top:0}
summary{cursor:pointer;color:var(--dim);font-size:12px;font-weight:600;letter-spacing:.06em;text-transform:uppercase}
canvas{width:100%;height:150px;display:block}
.chartbar{display:flex;align-items:center;gap:8px;flex-wrap:wrap;margin-bottom:6px}
.chartbar h2{margin:0;flex:1 1 auto}
#series{display:flex;gap:6px}
#series button{padding:5px 9px;font-size:12px}
#series button.on{background:#20313a;border-color:var(--acc);color:var(--acc);font-weight:600;box-shadow:0 0 0 2px var(--acc) inset,0 0 10px rgba(57,211,164,.45)}
#pauseBtn{padding:5px 10px;font-size:12px}
#pauseBtn.on{background:#3a331d;border-color:var(--warn);color:var(--warn)}
.chart{margin-top:8px}
.chart.hide{display:none}
.charthead{display:flex;justify-content:space-between;font-size:11px;color:var(--dim);margin-bottom:2px}
.charthead b{color:var(--txt);font-variant-numeric:tabular-nums}
#chRpm,#chCur{width:100%;height:140px;display:block}
#chartInfo{font-size:11px;color:var(--dim)}
#log{font:11px/1.5 ui-monospace,Consolas,monospace;color:var(--dim);max-height:110px;overflow:auto;background:#0d1218;border:1px solid var(--line);border-radius:8px;padding:8px;margin-top:8px;white-space:pre-wrap}
#log:empty{display:none}
.ztab{width:100%;border-collapse:collapse;font-size:12px}
.ztab th{text-align:left;font-weight:600;color:var(--dim);font-size:11px;padding:2px 4px}
.ztab td{padding:2px 4px}
.ztab td:first-child{color:var(--dim);width:18px}
.ztab input{width:100%;padding:4px 6px;font-size:12px}
#termOut{font:11px/1.5 ui-monospace,Consolas,monospace;color:var(--dim);max-height:130px;overflow:auto;background:#0d1218;border:1px solid var(--line);border-radius:8px;padding:8px;margin-top:8px;white-space:pre-wrap}
#csvBtn.on,#fastBtn.on{background:#3a331d;border-color:var(--warn);color:var(--warn)}
input[type=range]{width:100%;accent-color:#4aa3ff;margin:4px 0}
.modgrid{display:grid;grid-template-columns:1fr 1fr;gap:10px 16px}
.modgrid .f b{float:right;color:var(--txt)}
#modMsg{margin:6px 0 0;color:var(--dim);font-size:12px}
.hint{color:var(--dim);font-size:12px;margin:8px 0 0}
ul.legend{margin:6px 0 0;padding:0;list-style:none;font-size:11px;line-height:1.55;color:var(--dim)}
ul.legend li{display:flex;gap:6px}
ul.legend b{color:#c9d4e2;min-width:24px;font-weight:600;flex:0 0 auto}
.wide{grid-column:1/-1}
.wrap.stale .big,.wrap.stale .row b{opacity:.4}
.wrap.stale .bar i{opacity:.4}
</style>
</head>
<body>
<div class="wrap">
  <p style="margin:0 0 6px"><a href="/" style="color:#3b82f6;text-decoration:none">← на главную панель</a></p>
  <h1>Контроллер ДПТ · бездатчиковый<span class="sub">STM32F103C8T6 · ESP8266 D1 mini</span></h1>
  <div class="chips">
    <span id="stLink" class="chip">STM32: —</span>
    <span id="stWifi" class="chip">Wi-Fi: —</span>
    <span id="chipTrip" class="chip" hidden></span>
  </div>

  <div class="grid">

    <div class="card">
      <h2>Обороты</h2>
      <div class="big"><span id="rpm">—</span><small>об/мин</small></div>
      <div class="row"><span>задание</span><b id="rpmSet">—</b></div>
      <div class="row"><span>потенциометр PA2</span><b id="pot">—</b></div>
      <div class="row"><span>потенциометр PA3</span><b id="pot3">—</b></div>
    </div>

    <div class="card">
      <h2>Ток и ШИМ</h2>
      <div class="big"><span id="amp">—</span><small>А</small></div>
      <div class="row"><span>порог</span><b id="clA">—</b></div>
      <div class="row"><span>задание тока</span><b id="irefA">—</b></div>
      <div class="bar"><i id="iBar"></i></div>
      <div class="row"><span>RMS тока</span><b id="rmsA">—</b></div>
      <div class="row"><span>заполнение ШИМ</span><b id="duty">—</b></div>
      <div class="bar"><i id="dBar"></i></div>
      <div class="row"><span>напряжение: формула</span><b id="mv">—</b></div>
      <div class="row"><span>напряжение: датчик</span><b id="umvV">—</b></div>
      <div class="row"><span>расхождение</span><b id="uDif">—</b></div>
      <div class="row"><span>вес датчика</span><b id="uW">—</b></div>
      <div class="row"><span>разброс датчика</span><b id="uDiag">—</b></div>
      <div class="row"><span>источник U для модели</span><b id="uSrc">—</b></div>
      <div class="row"><span>P расчётная (mv × Iср)</span><b id="pwr">—</b></div>
      <div class="row"><span>P оценка (umv × Iср)</span><b id="pwrTerm">—</b></div>
    </div>

    <div class="card">
      <h2>Температура обмотки (оценка)</h2>
      <div class="big"><span id="thC">—</span><small>°C</small></div>
      <div class="bar"><i id="thBar"></i></div>
      <div class="row"><span>до 150 °C</span><b id="thPct">—</b></div>
      <div class="row"><span>R обмотки</span><b id="thR">—</b></div>
      <div class="row"><span>потери I²R</span><b id="thP">—</b></div>
    </div>

    <div class="card">
      <h2>Калибровка (окно 1 с)</h2>
      <div class="row"><span>U среднее</span><b id="uav">—</b></div>
      <div class="row"><span>I среднее</span><b id="iav">—</b></div>
      <div class="row"><span>обороты средние</span><b id="wav">—</b></div>
      <div class="row"><span>оценка по модели</span><b id="west">—</b></div>
      <div class="row"><span>разница с датчиком</span><b id="werr">—</b></div>
      <div class="row"><span>поправка модели</span><b id="ksc">—</b></div>
      <div class="row"><span>источник скорости</span><b id="spv">—</b></div>
      <div class="btns" style="grid-template-columns:1fr 1fr 1fr;margin:4px 0 0">
        <button data-cmd="SP0">Датчик</button>
        <button data-cmd="SP1">Модель</button>
        <button data-cmd="SP2">Авто</button>
      </div>
      <div class="row"><span>точка</span><b id="stv">—</b></div>
    </div>

    <div class="card">
      <h2>Состояние</h2>
      <div class="row"><span>инвертор</span><b id="sOn">—</b></div>
      <div class="row"><span>разблокировка</span><b id="sArm">—</b></div>
      <div class="row"><span>авторазблокировка</span><b id="sAd">—</b></div>
      <div class="row"><span>авария</span><b id="sTrip">—</b></div>
      <div class="row"><span>режим защиты</span><b id="sProt">—</b></div>
      <div class="row"><span>момент</span><b id="sTl">—</b></div>
      <div class="row"><span>тепловая / макс.</span><b id="sTeMe">—</b></div>
      <div class="row"><span>ПИД</span><b id="sAuto">—</b></div>
      <div class="row"><span>задатчик</span><b id="sVs">—</b></div>
      <div class="row"><span>диагностика</span><b id="cnt">—</b></div>
      <div class="row" style="margin-top:10px;padding-top:8px;border-top:1px dashed #202836"><span>прошивка STM32</span><b id="sFwStm">—</b></div>
      <div class="row"><span>прошивка ESP8266</span><b id="sFwEsp">—</b></div>
    </div>

    <div class="card">
      <h2>Энкодер</h2>
      <div class="row"><span>обороты контур / сырой</span><b id="encRpm">—</b></div>
      <div class="row"><span>годные фронты /с (eok)</span><b id="encEok">—</b></div>
      <div class="row"><span>глюки /с (eg)</span><b id="encEg">—</b></div>
      <div class="row"><span>разброс периодов, ‰ (esp)</span><b id="encEsp">—</b></div>
      <div class="row"><span>скважность прорези, ‰ (eduty)</span><b id="encDuty">—</b></div>
      <div class="row"><span>заполнение кольца (ecnt)</span><b id="encCnt">—</b></div>
      <div class="row"><span>последний период (eper)</span><b id="encPer">—</b></div>
      <div class="row"><span>возраст фронта (eage)</span><b id="encAge">—</b></div>
      <div class="row"><span>медиана 3 на низах (emed)</span><b id="encMed">—</b></div>
      <div class="row"><span>глюки: таймаут/коротк./ширина/антигл.</span><b id="encGl">—</b></div>
      <div class="row"><span>FR / FD / EW</span><b id="encFrFd">—</b></div>
      <div class="row"><span>защита TRIP_ENC</span><b id="encTrip">—</b></div>
      <pre id="encLog" style="font:11px/1.5 ui-monospace,Consolas,monospace;color:var(--dim);max-height:120px;overflow:auto;background:#0d1218;border:1px solid var(--line);border-radius:8px;padding:8px;margin-top:8px;white-space:pre-wrap">—</pre>
      <ul class="legend">
        <li><b>eok/eg</b> — годные и забракованные фронты за секунду.</li>
        <li><b>esp</b> — разброс периодов за оборот в промилле (биение диска): 0 идеально, 100 = 10 %.</li>
        <li><b>eduty</b> — скважность прорези в промилле: 500 = прорезь равна перемычке.</li>
        <li><b>eper/eage</b> — последний принятый период и возраст последнего фронта (мкс): растёт при обрыве/остановке.</li>
        <li><b>emed</b> — на низких оборотах (<333 об/мин) работает медиана трёх периодов.</li>
        <li><b>TRIP_ENC</b> — защита: «обрыв» (были фронты, потом пропали) или «залипание» (ШИМ высокий, обороты стоят).</li>
      </ul>
    </div>

    <div class="card">
      <h2>Управление</h2>
      <div class="btns">
        <button class="pri" id="armBtn">Разблокировать</button>
        <button class="dng" data-cmd="RS">Сброс аварии</button>
      </div>
      <div class="btns" style="margin-top:8px">
        <button class="pri" data-cmd="ON" id="onBtn">Пуск</button>
        <button data-cmd="OF">Стоп</button>
        <button data-cmd="HB">Кнопка</button>
      </div>
      <div class="btns" style="margin-top:8px">
        <input type="number" id="ad" min="0" max="60" step="0.5" placeholder="3" style="width:90px;font:13px ui-monospace,monospace;color:var(--txt);background:#0e131a;border:1px solid var(--line);border-radius:9px;padding:8px 10px">
        <span style="color:var(--dim);font-size:12px">с — авторазблокировка после старта</span>
        <button class="pri" id="adGo">Задать</button>
      </div>
      <p class="hint">После подачи питания выход заперт: «Пуск» и тумблер не действуют, пока не нажмёте «Разблокировать». Замок снова взводится при каждом включении.</p>
      <div class="row" style="margin-top:10px"><span>режим защиты</span></div>
      <div class="seg" id="modes">
        <button data-mode="0" title="мягкое выключение">0</button>
        <button data-mode="1" title="отладка">1</button>
        <button data-mode="2" title="тест: защита отключена">2</button>
        <button data-mode="3" title="тяговый, min-селектор">3</button>
      </div>
      <div style="margin-top:8px">
        <div class="tgl">Торк-лимит PA3 <span class="cmd">TL</span><label class="sw"><input type="checkbox" id="tl" data-on="tl"><span></span></label></div>
        <div class="tgl">Тепловая I&sup2;t <span class="cmd">TE</span><label class="sw"><input type="checkbox" id="te" data-on="te"><span></span></label></div>
        <div class="tgl">Максимальная &times;2 <span class="cmd">ME</span><label class="sw"><input type="checkbox" id="me" data-on="me"><span></span></label></div>
        <div class="tgl">Аппаратная защита <span class="cmd">HW</span><label class="sw"><input type="checkbox" id="hw" data-on="hw"><span></span></label></div>
        <div class="tgl">Авто-ПИД <span class="cmd">a / m</span><label class="sw"><input type="checkbox" id="auto" data-on="auto"><span></span></label></div>
        <div class="tgl">Контроль пульсаций <span class="cmd">r / s</span><label class="sw"><input type="checkbox" id="rip" data-on="rip"><span></span></label></div>
      </div>
      <ul class="legend">
        <li><b>TL</b> — ограничение момента: ширина ШИМ режется по аналоговому входу PA3.</li>
        <li><b>TE</b> — тепловая защита I&sup2;t: копит перегрев и отключает мотор.</li>
        <li><b>HW</b> — аппаратная защита BKIN (компаратор шунта): HW0 отключает реакцию на срыв, HW1 включает.</li>
        <li><b>ME</b> — разрешает кратковременный двойной предел тока.</li>
        <li><b>a / m</b> — авто-ПИД из таблицы зон или ручные коэффициенты.</li>
        <li><b>r / s</b> — контроль пульсаций тока.</li>
        <li><b>0..3</b> — режим защиты: 0 мягкий, 1 отладка, 2 тест без защиты, 3 тяговый.</li>
      </ul>
    </div>

    <div class="card">
      <h2>Задатчик оборотов</h2>
      <input type="range" id="rv" min="30" max="6000" step="10" value="1000">
      <div class="row"><span>RV</span><b><span id="rvVal">—</span> об/мин</b></div>
      <div class="btns" style="margin-top:8px">
        <button class="pri" id="rvGo">Задать</button>
        <button data-cmd="RP">На потенциометр</button>
        <button id="rvMode">Перейти на ползунок</button>
      </div>
      <div class="form" style="grid-template-columns:1fr 1fr;margin-top:8px">
        <label class="f">RL, об/мин<input type="number" id="rl" min="30" max="5900" step="10"></label>
        <label class="f">RH, об/мин<input type="number" id="rh" min="130" max="6000" step="10"></label>
      </div>
      <div class="btns" style="margin-top:8px">
        <button class="pri" id="rangeGo">Задать диапазон</button>
      </div>
      <div class="row"><span>рабочий диапазон RL..RH</span><b id="rvRange">—</b></div>
      <ul class="legend">
        <li><b>RV</b> — задание оборотов с панели в пределах RL..RH, действует вместо потенциометра; больше — быстрее.</li>
        <li><b>RP</b> — вернуть задание на потенциометр.</li>
        <li><b>RL..RH</b> — 30..6000 об/мин, между ними минимум 100; задание вне диапазона отвергнется, и ползунок RV шире не встанет.</li>
        <li><b>PG</b> — панель шлёт раз в секунду; если закрыть браузер, через 5 с сработает TRIP_COMM.</li>
      </ul>
    </div>

    <div class="card">
      <h2>ПИД скорости</h2>
      <div class="form">
        <label class="f">Kp<input type="number" id="kp" min="0" max="10000" step="1"></label>
        <label class="f">Ki<input type="number" id="ki" min="0" max="10000" step="1"></label>
        <label class="f">Kd<input type="number" id="kd" min="0" max="10000" step="1"></label>
      </div>
      <div class="btns" style="margin-top:8px">
        <button class="pri" id="pidGo">Применить</button>
        <button data-cmd="a">Авто</button>
        <button data-cmd="m">Ручной</button>
      </div>
      <div class="row"><span>действующие</span><b id="pidEff">—</b></div>
      <ul class="legend">
        <li><b>Kp</b> — 0..10000; больше — жёстче держит обороты, но даёт раскачку.</li>
        <li><b>Ki</b> — 0..10000; больше — быстрее убирает остаточную ошибку, но медлит и перерегулирует.</li>
        <li><b>Kd</b> — 0..10000; больше — гасит выбросы, усиливает шум энкодера.</li>
        <li><b>Авто</b> — коэффициенты берутся из таблицы зон, ручные не действуют.</li>
      </ul>
    </div>

    <div class="card">
      <h2>Разомкнутый контур</h2>
      <div class="btns">
        <button class="pri" id="olOn">Включить</button>
        <button id="olOff">Выключить</button>
      </div>
      <div class="row"><span>состояние</span><b id="olState">—</b></div>
      <div class="tgl">ШИМ с потенциометра (OT)<label class="sw"><input type="checkbox" id="ot"><span></span></label></div>
      <label class="f" style="margin-top:8px">OP, ‰
        <input type="number" id="op" min="0" max="900" step="5" placeholder="0">
      </label>
      <div class="btns" style="margin-top:8px">
        <button class="pri" id="opGo">Задать ШИМ</button>
      </div>
      <ul class="legend">
        <li><b>OL</b> — включить или выключить разомкнутый контур; при выходе ШИМ обнуляется.</li>
        <li><b>OP</b> — 0..900 промилле (0..90 %); больше — выше напряжение и ток, без обратной связи.</li>
        <li><b>OT</b> — брать задание ШИМ с потенциометра вместо OP.</li>
      </ul>
    </div>

    <div class="card">
      <h2>Тяговый режим</h2>
      <div class="btns">
        <button class="pri" id="tqOn">Включить</button>
        <button id="tqOff">Выключить</button>
      </div>
      <div class="row"><span>состояние</span><b id="tqState">—</b></div>
      <div class="form" style="margin-top:8px">
        <label class="f">TC, об/мин<input type="number" id="tc" min="30" max="6000" step="10"></label>
        <label class="f">TB<input type="number" id="tb" min="0" max="2000" step="10"></label>
        <label class="f">TZ<input type="number" id="tz" min="0" max="500" step="5"></label>
        <label class="f">TR<input type="number" id="tr" min="1" max="200" step="1"></label>
        <label class="f">TM, А<input type="number" id="tm" min="0" max="3.60" step="0.01"></label>
        <label class="f">TF, А<input type="number" id="tf" min="0" max="1.20" step="0.01"></label>
        <label class="f">TS, мс<input type="number" id="ts" min="0" max="600000" step="500"></label>
      </div>
      <div class="btns" style="margin-top:8px">
        <button class="pri" id="tqGo">Применить</button>
      </div>
      <p class="hint">Момент вместо скорости: уставка пересчитывается в ток. Взаимоисключающ с разомкнутым контуром.</p>
      <ul class="legend">
        <li><b>TC</b> — 30..6000 об/мин; выше него тяга плавно гасится.</li>
        <li><b>TB</b> — 0..2000 об/мин; больше — раньше начинается спад и длиннее полка.</li>
        <li><b>TZ</b> — 0..500 отсч. (≈0..0,6 А); больше — больше мёртвый ход ручки.</li>
        <li><b>TR</b> — 1..200 отсч. за такт 40 мс (≈0,001..0,24 А); больше — резче нарастает ток.</li>
        <li><b>TM</b> — 0..3,6 А; больше — выше предел; 0 — брать общий CL.</li>
        <li><b>TF</b> — 0..1,2 А; больше — сильнее минимальная тяга, ниже не опускается.</li>
        <li><b>TS</b> — 0..600000 мс; больше — дольше терпит стоянку под током.</li>
      </ul>
    </div>

    <div class="card">
      <h2>Плавность и сеть</h2>
      <div class="form">
        <label class="f">SS<input type="number" id="ss" min="1" max="100" step="1"></label>
        <label class="f">RU<input type="number" id="ru" min="1" max="100" step="1"></label>
        <label class="f">RD<input type="number" id="rd" min="1" max="100" step="1"></label>
      </div>
      <div class="form" style="grid-template-columns:1fr 1fr">
        <label class="f">UV, В<input type="number" id="uv" min="100" max="300" step="1"></label>
        <label class="f">P, мс<input type="number" id="pz" min="100" max="30000" step="100" placeholder="3000"></label>
      </div>
      <ul class="legend">
        <li><b>SS</b> — 1..100, прибавка ШИМ за такт 40 мс; больше — резче пуск: полный ход за 900/SS тактов.</li>
        <li><b>RU</b> — 1..100 об/мин за такт 40 мс (×25 = об/мин в секунду); больше — быстрее разгон.</li>
        <li><b>RD</b> — 1..100 об/мин за такт; больше — резче сброс задания.</li>
        <li><b>UV</b> — 100..300 В сети; по нему считается напряжение на двигателе.</li>
        <li><b>P</b> — 100..30000 мс; больше — дольше пауза после токовой защиты.</li>
      </ul>
      <div class="btns" style="margin-top:8px">
        <button class="pri" id="smoothGo">Применить</button>
        <button data-cmd="w">Сохранить в Flash</button>
      </div>
    </div>

    <div class="card wide">
      <h2>Модель: фильтры и шкала</h2>
      <div class="modgrid">
        <label class="f">EU, мс <b id="euV">355</b>
          <input type="range" id="euR" min="200" max="500" step="5" value="355"></label>
        <label class="f">EI, мс <b id="eiV">355</b>
          <input type="range" id="eiR" min="200" max="500" step="5" value="355"></label>
        <label class="f">UK, ‰ <b id="ukV">1480</b>
          <input type="range" id="ukR" min="1300" max="1700" step="5" value="1480"></label>
        <label class="f">UH, дВ <b id="uhV">600</b>
          <input type="range" id="uhR" min="400" max="800" step="5" value="600"></label>
        <label class="f" title="ограничение тока; менять только на остановленном моторе">CL, А <b id="clV">2.40</b>
          <input type="range" id="clR" min="1" max="3" step="0.01" value="2.4"></label>
        <label class="f">ED
          <select id="edS" style="width:100%"><option value="0">ED0 — 2 с</option><option value="1" selected>ED1 — 0.7 с</option></select></label>
        <label class="f">MT
          <select id="mtS" style="width:100%"><option value="0">MT0 — заводская</option><option value="1">MT1 — калиброванная</option></select></label>
        <label class="f">UO
          <select id="uoS" style="width:100%"><option value="0">UO0 — датчик</option><option value="1" selected>UO1 — формула</option></select></label>
      </div>
      <p id="modMsg">—</p>
      <label class="hint" style="display:flex;gap:8px;align-items:center;margin:6px 0">
        <input type="checkbox" id="hvChk"> автоперезапуск после раскачки (HV)
      </label>
      <p id="modInd" class="hint">—</p>
      <div class="btns" style="margin-top:8px">
        <button class="pri" id="modGo">Применить</button>
        <button id="modBase">Профиль: базовый</button>
        <button id="modBal">Баланс 300</button>
        <button id="modFast">Быстрый 250</button>
        <button id="modReset">Сбросить UI</button>
      </div>
      <ul class="legend">
        <li><b>EU</b> — фильтр напряжения в оценщике, мс. Больше — глаже, но модель опаздывает.</li>
        <li><b>EI</b> — фильтр тока, мс. Меньше — быстрее реакция; ниже 300 на холостых начинается болтанка (красное значение).</li>
        <li><b>UK</b> — масштаб шкалы модели, 1480 — рабочая точка; больше — модель считает выше.</li>
        <li><b>UH</b> — потолок по измеренному напряжению, дВ (600 = 60 В).</li>
        <li><b>CL</b> — ограничение тока, амперы (2.40 А ≈ 2003 отсчёта). Менять только на остановленном моторе.</li>
        <li><b>ED</b> — забывание оценки на выбеге: ED0 — 2 с, ED1 — 0.7 с.</li>
        <li><b>MT</b> — таблица kФ: MT0 заводская, MT1 калиброванная.</li>
        <li><b>UO</b> — источник напряжения: UO0 датчик, UO1 формула.</li>
        <li><b>EU/EI/ED</b> живут в RAM: после перезагрузки вернутся 355/355/ED1. UK/UH сохраняются командой «Сохранить в Flash».</li>
        <li><b>Применить</b> отправляет команды по одной и сверяет с прошивкой кадром cfg. На вращающемся моторе меняются только EU/EI/ED; UK/UH/CL/MT/UO — на остановленном (ползунки заблокированы).</li>
      </ul>
    </div>

    <div class="card wide" id="huntCard">
      <div class="chartbar"><h2>Автомат восстановления (HV)</h2><span id="huntMsg" class="hint">профиль из прошивки</span></div>
      <div class="modgrid">
        <label class="f">min_rpm <input type="number" id="h0" min="100" max="10000" step="10"></label>
        <label class="f">stable_ms <input type="number" id="h1" min="0" max="600000" step="100"></label>
        <label class="f">window_ms <input type="number" id="h2" min="100" max="3600000" step="100"></label>
        <label class="f">edges <input type="number" id="h3" min="1" max="100" step="1"></label>
        <label class="f">peak_err_rpm <input type="number" id="h4" min="0" max="5000" step="10"></label>
        <label class="f">ramp_down <input type="number" id="h5" min="1" max="1000" step="1"></label>
        <label class="f">stop_model_rpm <input type="number" id="h6" min="0" max="2000" step="10"></label>
        <label class="f">stop_enc_rpm <input type="number" id="h7" min="0" max="2000" step="10"></label>
        <label class="f">stop_duty <input type="number" id="h8" min="0" max="1000" step="1"></label>
        <label class="f">stop_hold_ms <input type="number" id="h9" min="0" max="60000" step="100"></label>
        <label class="f">stop_timeout_ms <input type="number" id="h10" min="0" max="3600000" step="100"></label>
        <label class="f">first_delay_ms <input type="number" id="h11" min="0" max="3600000" step="100"></label>
        <label class="f">kick_pct <input type="number" id="h12" min="1" max="100" step="1"></label>
        <label class="f">kick_ms <input type="number" id="h13" min="50" max="60000" step="50"></label>
        <label class="f">attempts <input type="number" id="h14" min="1" max="10" step="1"></label>
        <label class="f">retry_pause_ms <input type="number" id="h15" min="0" max="3600000" step="100"></label>
        <label class="f">restart_timeout_ms <input type="number" id="h16" min="100" max="3600000" step="100"></label>
        <label class="f">post_start_ms <input type="number" id="h17" min="0" max="3600000" step="100"></label>
        <label class="f">restart_limit <input type="number" id="h18" min="1" max="16" step="1"></label>
        <label class="f">restart_window_ms <input type="number" id="h19" min="0" max="3600000" step="100"></label>
        <label class="f">restart_i_pct <input type="number" id="h20" min="1" max="200" step="1"></label>
      </div>
      <label class="hint" style="display:flex;gap:8px;align-items:center;margin:8px 0">
        <input type="checkbox" id="h21"> HV — автомат включён
      </label>
      <div class="btns">
        <button class="pri" id="huntGet">Прочитать</button>
        <button class="pri" id="huntApply">Применить</button>
        <button id="huntSave">Сохранить в Flash</button>
        <button id="huntReset">Заводской профиль</button>
      </div>
    </div>

    <div class="card wide">
      <div class="chartbar">
        <h2>Зоны ПИД</h2>
        <button id="zdBtn">Выгрузить</button>
        <button data-cmd="ZR">Сброс</button>
        <button class="pri" id="zGo">Записать</button>
      </div>
      <table class="ztab" id="ztab">
        <thead><tr><th>#</th><th>об/мин</th><th>Kp</th><th>Ki</th><th>Kd</th></tr></thead>
        <tbody></tbody>
      </table>
      <p class="hint">Адаптивные коэффициенты по зонам оборотов. Kp, Ki, Kd — 0..10000; об/мин узла — 50..12000, значения выстраиваются по возрастанию. ZD приходит отдельной строкой и телеметрию не сбивает.</p>
    </div>

        <div class="card wide">
      <h2>Автонастройка</h2>
      <div class="btns">
        <button class="pri" id="calAt">Старт AT</button>
        <button id="calAx">Стоп AX</button>
        <button id="calRep">Отчёт AR</button>
        <button id="calAs">Сохранить AS</button>
      </div>
      <div id="calSt" class="hint">—</div>
      <pre id="calOut">—</pre>
    </div>

    <div class="card wide">
      <h2>Терминал</h2>
      <div class="btns">
        <input type="text" id="termIn" placeholder="команда, например KP300" autocomplete="off" style="flex:1 1 200px;min-width:0">
        <button class="pri" id="termGo">Отправить</button>
        <button id="csvBtn">Записать CSV</button>
        <button id="fastBtn" title="быстрый след срыва: 32 отсчёта по ~2.2 мс">Срыв</button>
        <select id="pollRate" title="период опроса STM32" style="font:inherit;color:var(--txt);background:#1d2530;border:1px solid var(--line);border-radius:9px;padding:8px 10px">
          <option value="300">опрос 300 мс</option>
          <option value="200">опрос 200 мс</option>
          <option value="150">опрос 150 мс</option>
        </select>
      </div>
      <pre id="termOut">—</pre>
    </div>

    <div class="card wide">
      <div class="chartbar">
        <h2>Графики</h2>
        <div id="series">
          <button data-series="rpm">Обороты</button>
          <button data-series="cur">Ток</button>
          <button data-series="both">Оба</button>
          <button data-series="volt">Напряжение</button>
          <button data-series="all">Все</button>
        </div>
        <button id="pauseBtn">Пауза</button>
        <label class="sw"><input type="checkbox" id="grRun" checked><span></span></label>
        <span style="color:var(--dim);font-size:12px">только при работе</span>
      </div>
      <div id="wrapRpm" class="chart">
        <div class="charthead"><span>Обороты, об/мин</span><b id="rpmNow">—</b></div>
        <canvas id="chRpm"></canvas>
      </div>
      <div id="wrapCur" class="chart">
        <div class="charthead"><span>Ток, А</span><b id="curNow">—</b></div>
        <canvas id="chCur"></canvas>
      </div>
      <div id="wrapVolt" class="chart hide">
        <div class="charthead"><span>Напряжение, В</span><b id="voltNow">—</b></div>
        <canvas id="chVolt"></canvas>
      </div>
      <div id="chartInfo"></div>
      <div id="log"></div>
    </div>

    <details class="card wide">
      <summary>Тонкая настройка</summary>
      <div class="form form4">
        <label class="f">FR<input type="number" id="fr" min="1" max="4" step="1"></label>
        <label class="f">FD<input type="number" id="fd" min="1" max="4" step="1"></label>
        <label class="f">SL<input type="number" id="sl" min="1" max="32" step="1"></label>
        <label class="f">EW, мкс<input type="number" id="ew" min="1000" max="60000" step="1000" placeholder="6000"></label>
        <label class="f">BT, мс<input type="number" id="bt" min="0" max="5000" step="100"></label>
        <label class="f">CP<input type="number" id="cp" min="1" max="5000" step="1"></label>
        <label class="f">CI<input type="number" id="ci" min="0" max="5000" step="1"></label>
        <label class="f">NT, %<input type="number" id="nt" min="1" max="100" step="1" placeholder="15"></label>
        <label class="f">NM, ×0.1<input type="number" id="nm" min="10" max="50" step="1" placeholder="20"></label>
        <label class="f">CL, А<input type="number" id="clv" min="0.05" max="3.5" step="0.01"></label>
        <label class="f">CN, А<input type="number" id="cnv" min="0.01" max="3.5" step="0.01"></label>
        <label class="f">DL, %<input type="number" id="dlv" min="0" max="90" step="1" placeholder="0"></label>
        <label class="f">R, Ом<input type="number" id="shunt" min="0.001" max="1" step="0.001"></label>
        <label class="f">G<input type="number" id="gain" min="1" max="100" step="0.1"></label>
      </div>
      <div class="tgl">Быстрый CP (NC)<label class="sw"><input type="checkbox" id="nc"><span></span></label></div>
      <ul class="legend">
        <li><b>FR</b> — 1..4; больше — сильнее сглаживает обороты, больше запаздывание.</li>
        <li><b>FD</b> — 1..4; больше — сильнее сглаживает D, меньше реакция на шум.</li>
        <li><b>SL</b> — 1..32; больше — реже пересчёт контура: медленнее, но устойчивее; заводское 16.</li>
        <li><b>EW</b> — 1000..60000 мкс; окно усреднения периода энкодера (RAM, после сброса 6000). Меньше — быстрее реакция, больше — глаже.</li>
        <li><b>BT</b> — 0 или 100..5000 мс; больше — дольше держит 1,6× тока при набросе; 1..99 не принимается.</li>
        <li><b>CP</b> — 1..5000; больше — жёстче держит ток, но склоннее к раскачке.</li>
        <li><b>CI</b> — 0..5000; больше — быстрее убирает ошибку, но склоннее к перерегулированию.</li>
        <li><b>NC</b> — быстрый CP: при ошибке тока больше NT % от уставки коэффициент умножается на NM/10; NC0 — выключено.</li>
        <li><b>NT</b> — 1..100 %; порог ошибки тока, выше которого включается быстрый CP.</li>
        <li><b>NM</b> — 10..50, то есть ×1.0..×5.0; во сколько раз поднимается CP выше порога.</li>
        <li><b>CL</b> — 0,06..3,6 А; выше — больше момент и нагрев; в прошивку уходит в отсчётах.</li>
        <li><b>CN</b> — 0,006..CL; выше — выше нижняя граница порога PA3, выше CL не поднимается.</li>
        <li><b>DL</b> — 0..90 %, потолок скважности (0 — без ограничения). Защита от разноса: если энкодер откажет и обороты «пропадут», ШИМ упрётся в этот предел. Полоса скважности желтеет выше 75 % предела и краснеет выше 95 %.</li>
        <li><b>R, G</b> — шунт и усиление только для пересчёта в амперы в браузере, в STM32 не уходят.</li>
      </ul>
      <div class="btns" style="margin-top:8px">
        <button class="pri" id="advGo">Применить</button>
        <button data-cmd="ZD">Выгрузить зоны</button>
        <button data-cmd="ZR">Зоны по умолчанию</button>
        <button data-cmd="j">Вернуть JSON</button>
        <button data-cmd="WE1">Мост ВКЛ</button>
        <button data-cmd="WE0">Мост ВЫКЛ</button>
      </div>
      <p class="hint">WE0 выключает телеметрию и команды по Wi-Fi до перезагрузки STM32 — панель перестанет получать кадры.</p>

      <h3 style="margin:16px 0 8px">Модель (SP1/SP2)</h3>
      <div class="form form4">
        <label class="f">MK, ‰<input type="number" id="mk" min="0" max="2000" step="10" value="400"></label>
        <label class="f">MI, ‰<input type="number" id="mi" min="0" max="2000" step="10" value="100"></label>
        <label class="f">MD, ‰<input type="number" id="md" min="0" max="2000" step="10" value="0"></label>
        <label class="f">Таблица kФ<select id="mt" style="font:inherit;width:100%;color:var(--txt);background:#1d2530;border:1px solid var(--line);border-radius:9px;padding:8px 10px"><option value="1" selected>Калиброванная</option><option value="0">Заводская (×0.9)</option></select></label>
      </div>
      <div class="tgl">MF — заморозить est_scale<label class="sw"><input type="checkbox" id="mf" checked><span></span></label></div>
      <div class="tgl">MR — ripple не трогает kp/kd<label class="sw"><input type="checkbox" id="mr" checked><span></span></label></div>
      <div class="tgl">MQ — без прямой связи по току<label class="sw"><input type="checkbox" id="mq" checked><span></span></label></div>
      <div class="btns" style="margin-top:8px">
        <button class="pri" id="modelGo">Применить модельные</button>
      </div>
      <p class="hint">MK/MI/MD — промилле от базовых (1000 = штатно). Для P-only: 250/0/0; под нагрузкой обороты просядут — это ожидаемо. MF/MR/MQ — 1 = заморозка/отключение. MT — таблица kФ: калиброванная из Flash или заводская с масштабом 0.900.</p>
    </details>

    <details>
      <summary>Журнал аварий</summary>
      <div class="btns" style="margin-top:8px">
        <button class="pri" id="elBtn">Запросить журнал (EL)</button>
      </div>
      <table style="width:100%;border-collapse:collapse;margin-top:8px;font-size:13px">
        <thead><tr><th style="text-align:left">Код</th><th>Время</th><th>Обороты</th><th>Ток</th><th>ШИМ</th></tr></thead>
        <tbody id="tlogBody"><tr><td colspan="5" style="opacity:.6">—</td></tr></tbody>
      </table>
      <p class="hint">Последние 16 срабатываний с параметрами в момент аварии. Журнал живёт в STM32: переживает сброс защёлки, но не перезагрузку.</p>
    </details>

  </div>
</div>
<script>
var $=function(i){return document.getElementById(i)};
/* Калибровка тока: 1 А = 4095 * R * G / 3.3 отсчётов.
   По умолчанию — шунт 0.082 Ом и усиление ACPL-C790 8.2 (Core/Inc/mc.h,
   I_CNT_PER_A = 834). Свои значения хранятся в браузере. */
var SHUNT=0.082, GAIN=8.2;
function icnt(){ return 4095*SHUNT*GAIN/3.3; }
function csvq(v){ v=(v===undefined||v===null)?'':String(v); return /[",\n\r]/.test(v)?'"'+v.replace(/"/g,'""')+'"':v; }
var TRIP=['норма','перегрузка','пик тока','тепловая I\u00B2t','энкодер','разгон','стоянка под током','датчик тока','обрыв якоря','потеря связи','watchdog','аппаратный BKIN','останов SP1'];
var PROT=['0 · мягкий','1 · отладка','2 · ТЕСТ','3 · тяговый'];
var ON_SW=['кнопка','ON','OF'];
var st=null, hist=[], logs=[], chartT=0, lastCl='', lastUp=0, lastOn=false;
var armed=null;   /* последнее известное состояние защёлки UL */
var WIN_MS=60000, series='both', paused=false;
try{
  var _s=parseFloat(localStorage.getItem('shunt')); if(_s>0) SHUNT=_s;
  var _g=parseFloat(localStorage.getItem('gain'));  if(_g>0) GAIN=_g;
  var _r=localStorage.getItem('chartSeries'); if(_r) series=_r;
  paused = localStorage.getItem('chartPaused')==='1';
}catch(e){}

function addLog(s){
  var t=new Date();
  logs.push(('0'+t.getHours()).slice(-2)+':'+('0'+t.getMinutes()).slice(-2)+':'+('0'+t.getSeconds()).slice(-2)+' '+s);
  if(logs.length>40) logs.shift();
  $('log').textContent=logs.join('\n');
}

/* --- Отправка команд ---------------------------------------------------
   ESP8266 обслуживает HTTP-запросы по одному. Кнопка «Применить» шлёт
   сразу 5–7 команд; такая пачка обгоняла сервер, часть запросов терялась,
   и окно показывало старое значение — «то запишется, то нет». Теперь
   команды уходят строго по одной, с паузой на закрытие соединения, и
   каждая подтверждается ответом 200. Пока очередь не пуста, опрос
   телеметрии стоит: до записи ему всё равно нечего показать нового. */
var cmdQ=[], cmdOn=false;

function cmd(c){
  /* O-кадры (осциллограф) уходят только по USB: в мост Wi-Fi прошивка их
     не отдаёт вовсе. Включив 'o' через панель, мы просто перестанем получать
     телеметрию — поэтому не отправляем и говорим об этом в журнале. */
  if(c==='o'){
    addLog('\u2715 o: O-кадры идут только по USB, через Wi-Fi панель ослепнет');
    return Promise.resolve(false);
  }
  return new Promise(function(done){
    cmdQ.push({c:c, done:done, tries:0});
    cmdPump();
  });
}

function cmdPump(){
  if(cmdOn || !cmdQ.length) return;
  var it=cmdQ[0], fired=false;
  cmdOn=true;
  var tmo=setTimeout(function(){ done(false); },4000);
  function done(ok){
    if(fired) return;
    fired=true; clearTimeout(tmo);
    if(ok){
      addLog('\u2192 '+it.c);
      cmdQ.shift(); cmdOn=false; it.done(true);
      setTimeout(cmdPump,40);
      return;
    }
    if(++it.tries<3){ cmdOn=false; setTimeout(cmdPump,300); return; }
    addLog('\u2715 '+it.c+' — нет связи');
    cmdQ.shift(); cmdOn=false; it.done(false);
    setTimeout(cmdPump,40);
  }
  fetch('/api/cmd?c='+encodeURIComponent(it.c),{cache:'no-store'}).then(function(r){
    if(!r.ok) throw 0;
    done(true);
  }).catch(function(){ done(false); });
}

/* --- Запись из окошечек с проверкой -----------------------------------
   После «Применить» панель смотрит на кадр телеметрии: что не дошло —
   повторяется один раз, и только потом в журнал уходит «не принято».
   Окно само покажет фактическое значение из платы. */
function gf(k){ return function(j){ return j[k]; }; }

function whenIdle(cb){
  if(cmdOn || cmdQ.length){ setTimeout(function(){ whenIdle(cb); },60); return; }
  cb();
}

function commit(list){
  var items=[];
  for(var i=0;i<list.length;i++){
    if(!list[i] || !list[i].c) continue;
    items.push(list[i]);
    cmd(list[i].c);
  }
  if(!items.length) return;
  whenIdle(function(){ setTimeout(function(){ checkCommit(items,0); },700); });
}

function checkCommit(items,again){
  if(!st) return;
  var bad=[], nm=[];
  for(var i=0;i<items.length;i++){
    var it=items[i];
    if(!it.get) continue;
    var cur=it.get(st);
    if(cur===undefined) continue;
    if(Math.abs(cur-it.want)>(it.tol||0)){ bad.push(it); nm.push(it.c); }
  }
  if(!bad.length) return;
  if(again===0){
    addLog('\u21bb не принято: '+nm.join(', ')+' — повтор');
    for(var k=0;k<bad.length;k++) cmd(bad[k].c);
    whenIdle(function(){ setTimeout(function(){ checkCommit(bad,1); },700); });
  } else {
    addLog('\u2715 не принято: '+nm.join(', '));
  }
}

$('armBtn').onclick=function(){ cmd(armed?'UL0':'UL1'); };

document.addEventListener('click',function(e){
  var b=e.target.closest('[data-cmd]');
  if(b){
    if(b.dataset.cmd==='w'){
      if(st && st.on){ alert('Мотор работает (on=1): прошивка проигнорирует запись в Flash. Сначала остановите двигатель.'); return; }
      if(!confirm('Записать настройки в Flash STM32?')) return;
    }
    if(b.dataset.cmd==='WE0' && !confirm('Мост Wi-Fi выключится до перезагрузки STM32 — панель перестанет получать данные. Продолжить?')) return;
    cmd(b.dataset.cmd); return;
  }
  var m=e.target.closest('[data-mode]');
  if(m){
    if(m.dataset.mode==='2' && !confirm('Режим 2 — защита отключена. Пока он включён, мотор остаётся без токовой и тепловой защиты. Включить?')) return;
    cmd(m.dataset.mode);
  }
});

document.addEventListener('change',function(e){
  var t=e.target, key=t.dataset.on;
  if(!key) return;
  var pairs={tl:['TL0','TL1'],te:['TE0','TE1'],me:['ME0','ME1'],hw:['HW0','HW1'],auto:['m','a'],rip:['s','r']};
  var p=pairs[key];
  if(p) cmd(p[t.checked?1:0]);
});

function link(ok,txt){
  var el=$('stLink'); el.textContent=txt; el.className='chip '+(ok?'ok':'bad');
}

/* Флаг от перекрытия запросов: при опросе 100 мс медленный ответ Wi-Fi
   иначе запускает второй fetch поверх первого и копит очередь. */
var pollBusy=false;
async function poll(){
  if(pollBusy) return;
  if(cmdOn) return;          /* идёт запись — не отнимаем у сервера соединение */
  pollBusy=true;
  try{
    var r=await fetch('/api/data',{cache:'no-store'});
    var h=r.headers.get('X-Stm')||'none';
    var age=parseInt(r.headers.get('X-Frame-Age')||'0',10)||0;
    var j=JSON.parse(await r.text());
    if(j && j.cfg){ window.cfg=j.cfg; if(window.onCfg) window.onCfg(j.cfg); return; }
    if(j && j.hg){ window.hg=j.hg; if(window.onHg) window.onHg(j); return; }
    if(j && j.lt){ window.lt=j.lt; window.lcn=(j.lcn!==undefined?j.lcn:window.lcn); return; }
    if(j && (j.fta || j.ftb)){
      if(j.fs!==undefined && j.fs!==window.fastSeq){ window.fastSeq=j.fs; window.fastRows=[]; window.fastGotA=false; window.fastGotB=false; }
      if(!window.fastRows) window.fastRows=[];
      if(j.fta && !window.fastGotA){ window.fastRows=window.fastRows.concat(j.fta); window.fastGotA=true; }
      if(j.ftb && !window.fastGotB){ window.fastRows=window.fastRows.concat(j.ftb); window.fastGotB=true; }
      var fb=$('fastBtn'); if(fb){ fb.textContent=(window.fastGotA&&window.fastGotB)?'Скачать срыв':'Срыв'; if(window.fastGotA) fb.classList.add('on'); }
      link(true,'STM32: онлайн'); dim(false);
      termLog('след срыва: '+(j.fta?j.fta.length:0)+(j.ftb?('/'+j.ftb.length):'')+' отсч.');
      return;
    }
    if(!j || j.rpm===undefined){
      dim(true);
      link(false, h==='stale'?('STM32: молчит '+Math.round(age/1000)+' с'):'STM32: нет кадров');
      return;
    }
    st=j; render(j);
    if(window.modFreeze) window.modFreeze(j.on);
    if($('modInd')) $('modInd').textContent='west '+modFmt(j.west,0)+' · wsv '+modFmt(j.wsv,0)+' · uf '+modFmt(j.uf,1)+' · ifs '+modFmt(j.ifs,0)+' · nrw '+modFmt(j.nrw,0)+' · sint '+modFmt(j.sint,0);
    if(!cfgAsked){ cfgAsked=true; modAsk(); }
    if($('calSt')&&j.cal!==undefined){ $('calSt').textContent='калибровка: '+j.cal+' · точка '+(j.calpt!==undefined?j.calpt:'—')+' · цель '+(j.cali!==undefined?j.cali:'—')+' мА'+(j.calpass?' · PASS':'')+' · ток '+(j.cur!==undefined?(j.cur/icnt()).toFixed(2):'—')+' А'+(j.calwhy?' · why '+j.calwhy:'')+(j.sok?' · AS сохранено':''); }
    if(csvOn && csvRows.length<20000){
      var ic0=icnt();
      /* В каждой строке не только данные, но и действующие настройки:
         по ним видно, при каких фильтрах и порогах шла запись. */
csvRows.push([(Date.now()/1000).toFixed(2), j.rpm, j.rpm_set,
(j.renc!==undefined?j.renc:''), (j.eq!==undefined?j.eq:''),
(j.cur/ic0).toFixed(3), (j.rms/ic0).toFixed(3),
        (j.duty/10).toFixed(1), j.trip,
        (j.iref/ic0).toFixed(3), (j.cl/ic0).toFixed(2),
        j.limit, j.bst, j.pot, j.on, j.ul, j.prot, j.tq, j.ol, j.auto,
        j.kpu, j.kiu, j.kdu, j.kpm, j.kdm,
        j.bk, j.bki, j.bkd,
        j.cikp, j.ciki,
        (j.th!==undefined?(j.th/10).toFixed(1):''), (j.rr!==undefined?j.rr:''), (j.pl!==undefined?j.pl:''), (j.thp!==undefined?(j.thp/10).toFixed(0):''), (j.thf!==undefined?j.thf:''), (j.tht!==undefined?j.tht:''), (j.thi!==undefined?j.thi:''),
        j.eg, j.eok, (j.ew!==undefined?j.ew:''), (j.eper!==undefined?j.eper:''), (j.eage!==undefined?j.eage:''), (j.emed!==undefined?j.emed:''), (j.eglt!==undefined?j.eglt:''), (j.egls!==undefined?j.egls:''), (j.eglw!==undefined?j.eglw:''), (j.egla!==undefined?j.egla:''), (j.ereason!==undefined?j.ereason:''), j.esp, j.eduty, j.ovr,
        j.fr, j.fd, j.sl, j.ss, j.ru, j.rd, j.bt,
        (j.cls/ic0).toFixed(2), (j.cn/ic0).toFixed(2),
        j.tcap, j.tband, j.tdz, j.trate,
        (j.timax/ic0).toFixed(2), (j.tfloor/ic0).toFixed(2), j.thold,
        j.kp, j.ki, j.kd, (j.tqp!==undefined?j.tqp:''), lastUp, (j.on_sw!==undefined?j.on_sw:''), (j.tg!==undefined?j.tg:''), (j.rmp!==undefined?j.rmp:''), (j.rs!==undefined?j.rs:''), (j.rn!==undefined?j.rn:''), (j.ht!==undefined?j.ht:''), (j.soft!==undefined?j.soft:''), (j.ecnt!==undefined?j.ecnt:''), csvq(j.mfw||''), (j.swant!==undefined?(j.swant/ic0).toFixed(3):''), (j.sint!==undefined?j.sint:''), (j.wp!==undefined?(j.wp/ic0).toFixed(3):''), (j.ff!==undefined?(j.ff/ic0).toFixed(3):''), (j.tfr!==undefined?j.tfr:''), (j.uok!==undefined?j.uok:''), (j.ubs!==undefined?j.ubs:''), (j.wtx!==undefined?j.wtx:''), (j.wdr!==undefined?j.wdr:''), (j.nc!==undefined?j.nc:''), (j.nt!==undefined?j.nt:''), (j.nm!==undefined?j.nm:''), csvq(j.kl||''), csvq(lastCl)].join(',')+'\n');
    }
    if(h==='ok'){ link(true,'STM32: онлайн'); dim(false); pushHist(j); }
    else { link(false,'STM32: молчит '+Math.round(age/1000)+' с'); dim(true); }
  }catch(e){ dim(true); link(false,'STM32: нет связи'); }
  finally{ pollBusy=false; }
}

function dim(on){
  var w=document.querySelector('.wrap');
  if(w) w.classList.toggle('stale',!!on);
}

function bar(id,p){
  var el=$(id); el.style.width=Math.max(0,Math.min(100,p))+'%';
  el.className=p>95?'bad':(p>75?'warn':'');
}

function setTxt(id,v,cls){
  var el=$(id); el.textContent=v;
  el.className=cls||'';
}

var lastEdit={};
document.addEventListener('input',function(e){ if(e.target && e.target.id) lastEdit[e.target.id]=Date.now(); });
function setVal(id,v){
  var el=$(id);
  if(!el || document.activeElement===el) return;
  if(Date.now()-(lastEdit[id]||0)<2500) return;
  el.value=v;
}
function setChk(id,v){ var el=$(id); if(el && document.activeElement!==el) el.checked=!!v; }

function render(j){
  $('rpm').textContent=j.rpm;
  $('rpmSet').textContent=j.rpm_set+' об/мин';
  $('pot').textContent=j.pot;
  $('pot3').textContent=(j.tqp!==undefined?j.tqp:'—');

  var ic=icnt(), amp=j.cur/ic, cl=j.cl/ic, rms=j.rms/ic;
  $('amp').textContent=amp.toFixed(2);
  $('clA').textContent=cl.toFixed(2)+' А';
  $('rmsA').textContent=rms.toFixed(2)+' А';
  bar('iBar', cl>0 ? amp/cl*100 : 0);

  $('irefA').textContent=(j.iref/icnt()).toFixed(2)+' А';
  $('duty').textContent=(j.duty/10).toFixed(1)+' %';
  /* Цвет полосы скважности привязан к пределу DL: зелёный, пока далеко,
     жёлтый — выше 75 % предела, красный — выше 95 %. Без предела (dl=0)
     шкала остаётся от PWM_MAX, как было. */
  var dlm=(j.dl!==undefined?j.dl:0);
  bar('dBar', dlm>0 ? (j.duty/(dlm*10)*100) : (j.duty/9));
  $('mv').textContent=j.mv+' В';
  /* Оба напряжения в ОДНОЙ шкале: ucv — формула, usv — датчик, уже умноженный
     на UK в прошивке (дВ). Сырое umv (делитель 167.4) для сравнения не
     годится: оно в 1.48 раза меньше и давало «расхождение 40 %» на ровном
     месте. Ниже 4–5 % скважности датчик проваливается — это видно по строке.
     «Вес датчика» — сколько его подмешано к формуле в режиме UO0. */
  var uLive=(Number(j.uok2)===1), uTrust=(Number(j.uval)===1);
  if(j.usv!==undefined && j.ucv!==undefined){
    var uS=j.usv/10, uF=j.ucv/10, dU=uS-uF;
    $('umvV').textContent=uS.toFixed(1)+' В · '+(uLive?'жив':'НЕТ');
    $('umvV').className=uLive?'':'v-warn';
    $('uDif').textContent=(uLive && uF>0.5)
      ? ((dU>=0?'+':'')+dU.toFixed(1)+' В · '+(dU*100/uF).toFixed(0)+' %')
      : '—';
  } else if(j.umv!==undefined){
    var uS=j.umv/1000, uF=(j.mv||0), dU=uF-uS;
    $('umvV').textContent=uS.toFixed(1)+' В · '+(j.uok2?'жив':'НЕТ');
    $('umvV').className=j.uok2?'':'v-warn';
    $('uDif').textContent=(uS>0.5)
      ? ((dU>=0?'+':'')+dU.toFixed(1)+' В · '+(dU*100/uS).toFixed(0)+' %')
      : '—';
  }
  /* Вес показываем всегда, независимо от наличия той или иной шкалы. */
  $('uW').textContent=(j.wsv!==undefined ? ((j.wsv/10).toFixed(0)+' % · '+(uTrust?'UO0':'UO1')) : '—');
  $('uDiag').textContent=(j.ud&&j.ud[1]!==undefined)?((j.ud[1]*0.135).toFixed(1)+' В · синф. '+(j.ud[3]*0.135).toFixed(1)+' В · скачков '+(j.ud[4]||0)+'/'+(j.ud[5]||0)):'—';
  setTxt('uSrc', j.uval?'датчик (UK)':'формула (duty·UV)',
         j.uval?'v-ok':'v-warn');
  /* mv — расчёт по duty (не измерение); umv — сглаженное среднее с датчика.
     Это оценки по средним, а не активная мощность P_act = mean(u·i). */
  var pwr=j.mv*amp;
  $('pwr').textContent=(pwr>=100?Math.round(pwr):pwr.toFixed(1))+' Вт';
  var pTerm=(j.umv!==undefined)?(j.umv/1000)*amp:null;
  $('pwrTerm').textContent=pTerm===null?'—':
    ((pTerm>=100?Math.round(pTerm):pTerm.toFixed(1))+' Вт · оценка');
  if(j.th!==undefined){
    var tC=j.th/10;
    $('thC').textContent=tC.toFixed(1);
    var tp=(j.thp!==undefined?j.thp/10:0);
    $('thPct').textContent=tp.toFixed(0)+' %';
    bar('thBar', tp);
    $('thC').style.color=tC>=130?'var(--bad)':(tC>=90?'var(--warn)':'');
    if(j.rr!==undefined) $('thR').textContent=(j.rr/1000).toFixed(2)+' Ом';
    if(j.pl!==undefined) $('thP').textContent=j.pl+' Вт';
  }
  $('rpmNow').textContent=j.rpm+' об/мин';
  $('curNow').textContent=amp.toFixed(2)+' А';
  if($('voltNow')) $('voltNow').textContent=(j.usv!==undefined?(j.usv/10).toFixed(1)+' В':'—');

  /* Калибровочное окно прошивки: средние за 1 с и признак того, что режим
     установился. Нужно для снятия точек U/I/обороты при подгонке модели. */
  if(j.uav!==undefined){
    $('uav').textContent=j.uav+' В';
    $('iav').textContent=(j.iav/ic).toFixed(2)+' А';
    $('wav').textContent=j.wav+' об/мин';
    if(j.west!==undefined){
      $('west').textContent=j.west+' об/мин';
      var dw=j.west-j.rpm;
      setTxt('werr', (dw>0?'+':'')+Math.round(dw)+' об/мин', Math.abs(dw)<250?'v-ok':'v-warn');
      if(j.ksc!==undefined) $('ksc').textContent=(j.ksc/1000).toFixed(3);
      if(j.sp!==undefined) $('spv').textContent=(j.sps===2?'авто: ':'')+(j.sp?'модель':'датчик');
    }
    setTxt('stv', j.st?'установилось':'переходный', j.st?'v-ok':'v-warn');
  }

  lastOn=!!j.on;
  setTxt('sOn',(j.on?'ВКЛ':'ВЫКЛ')+' · '+(ON_SW[j.on_sw]||'—'), j.on?'v-ok':'v-bad');
  if(j.ad!==undefined) setTxt('sAd',(j.ad/1000).toFixed(1)+' с');
  /* UL нет в старых прошивках: тогда просто не показываем и не блокируем кнопки */
  var ul=(typeof j.ul==='number')?j.ul:null;
  armed=(ul===null)?null:!!ul;
  setTxt('sArm', ul===null?'—':(ul?'разрешено':'заблокировано'),
         ul===1?'v-ok':(ul===0?'v-warn':''));
  $('armBtn').textContent = (ul===1)?'Заблокировать':'Разблокировать';
  if(ul!==null) $('onBtn').disabled = !ul;
  setTxt('sTrip', j.trip?(TRIP[j.trip]||('код '+j.trip)):'нет', j.trip?'v-bad':'v-ok');
  setTxt('sProt', PROT[j.prot]||('режим '+j.prot), j.prot===2?'v-warn':'');
  setTxt('sTl', j.tl?'PA3 (ограничитель)':'полный ток', j.tl?'':'v-warn');
  setTxt('sTeMe',(j.te?'TE вкл':'TE выкл')+' / '+(j.me?'ME вкл':'ME выкл'), (j.te&&j.me)?'v-ok':'');
  setTxt('sAuto',(j.auto?'авто':'ручной')+(j.rip?' · пульсации':''), j.auto?'v-ok':'');
  setTxt('sVs', j.vs?('RV '+j.vr):'потенциометр', j.vs?'v-warn':'');
  /* Версия STM32 приходит в кадре (mfw), версия ESP — своя константа,
     её панель берёт из /api/info. Обе стоят рядом в «Состоянии». */
  if(j.mfw && $('sFwStm')) $('sFwStm').textContent=j.mfw;
  /* --- Диагностика энкодера ------------------------------------------- */
  if($('encRpm')) $('encRpm').textContent=(j.rpm!==undefined?j.rpm:'—')+' / '+(j.renc!==undefined?j.renc:'—');
  if($('encEok')) $('encEok').textContent=(j.eok!==undefined?j.eok:'—');
  if($('encEg'))  $('encEg').textContent=(j.eg!==undefined?j.eg:'—');
  if($('encEsp')) $('encEsp').textContent=(j.esp!==undefined?j.esp:'—');
  if($('encDuty'))$('encDuty').textContent=(j.eduty!==undefined?j.eduty:'—');
  if($('encCnt')) $('encCnt').textContent=(j.ecnt!==undefined?j.ecnt:'—');
  if($('encPer')) $('encPer').textContent=(j.eper!==undefined?j.eper:'—')+' мкс';
  if($('encAge')) $('encAge').textContent=(j.eage!==undefined?j.eage:'—')+' мкс';
  if($('encMed')) $('encMed').textContent=(j.emed?'ДА':'—');
  if($('encGl'))  $('encGl').textContent='т'+(j.eglt||0)+' к'+(j.egls||0)+' ш'+(j.eglw||0)+' а'+(j.egla||0);
  if($('encFrFd'))$('encFrFd').textContent=(j.fr!==undefined?j.fr:'—')+' / '+(j.fd!==undefined?j.fd:'—')+' / '+(j.ew!==undefined?j.ew:'—');
  if($('encTrip')){
    var er=(j.trip===4)?('TRIP_ENC'+(j.ereason===1?' · обрыв':(j.ereason===2?' · залипание':''))):'—';
    setTxt('encTrip', er, (j.trip===4)?'v-warn':'v-ok');
  }
  if($('encLog')){
    window.encLogN=(window.encLogN||0)+1;
    if(window.encLogN%10===0){
      var l=new Date().toLocaleTimeString().slice(0,8)+' eok '+(j.eok||0)+' eg '+(j.eg||0)+' esp '+(j.esp||0)+' eduty '+(j.eduty||0)+' eper '+(j.eper||0)+' eage '+(j.eage||0)+' med '+(j.emed?1:0)+' trip '+j.trip+(j.trip===4?(' ('+j.ereason+')'):'');
      var el=$('encLog'); el.textContent=(l+'\n'+el.textContent).split('\n').slice(0,10).join('\n');
    }
  }
  if(j.mt!==undefined && $('mt')) $('mt').value=String(j.mt);
  setTxt('olState', j.ol?('включён · '+((j.olduty||0)/10).toFixed(1)+' %'):'выключен', j.ol?'v-warn':'');
  if(j.ol) setVal('op', j.olduty);
  setTxt('tqState', j.tq?'включён':'выключен', j.tq?'v-warn':'');
  setVal('tc',j.tcap); setVal('tb',j.tband); setVal('tz',j.tdz); setVal('tr',j.trate);
  setVal('tm',(j.timax/ic).toFixed(2)); setVal('tf',(j.tfloor/ic).toFixed(2));
  setVal('ts',j.thold);

  var ct=$('chipTrip');
  if(j.trip){
    ct.hidden=false; ct.textContent='АВАРИЯ: '+(TRIP[j.trip]||j.trip); ct.className='chip bad';
  } else ct.hidden=true;

  var btns=document.querySelectorAll('[data-mode]');
  for(var i=0;i<btns.length;i++) btns[i].classList.toggle('on', +btns[i].dataset.mode===j.prot);

  setChk('tl',j.tl); setChk('te',j.te); setChk('me',j.me); setChk('hw',j.hw);
  if(typeof j.nc==='number') $('nc').checked=!!j.nc;
  if(typeof j.nt==='number') setVal('nt',j.nt);
  if(typeof j.nm==='number') setVal('nm',j.nm);
  setChk('auto',j.auto); setChk('rip',j.rip);

  var rv=$('rv');
  rv.min=j.rlo; rv.max=j.rhi;
  /* Пока идёт рампа после отправки задания, кадр не должен дёргать
     ползунок назад — иначе он «колеблется» между старым и новым. */
  if(document.activeElement!==rv && (Date.now()-(window.rvLockT||0))>2500)
    rv.value=j.vs?j.vr:j.rpm_set;
  $('rvVal').textContent=rv.value;
  $('rvRange').textContent=j.rlo+'…'+j.rhi;
  setVal('rl',j.rlo); setVal('rh',j.rhi);

  setVal('kp',j.kpu); setVal('ki',j.kiu); setVal('kd',j.kdu);
  $('pidEff').textContent=j.kp+' / '+j.ki+' / '+j.kd;
  setVal('ss',j.ss); setVal('ru',j.ru); setVal('rd',j.rd); setVal('uv',j.uv);
  setVal('fr',j.fr); setVal('fd',j.fd); setVal('sl',j.sl);
  setVal('cp',j.cikp); setVal('ci',j.ciki); setVal('bt',j.bt);
  setVal('clv',(j.cls/ic).toFixed(2)); setVal('cnv',(j.cn/ic).toFixed(2));
  setVal('dlv',(j.dl!==undefined?j.dl:0));
}

/* --- Графики: два независимых полотна, окно 60 с по времени --- */

function pushHist(j){
  if($('grRun').checked && !lastOn) return;
  var ic=icnt(), now=Date.now();
  hist.push({t:now, r:j.rpm, rs:j.rpm_set, a:j.cur/ic, rms:j.rms/ic,
                uv:(j.usv!==undefined?j.usv/10:null), vc:(j.ucv!==undefined?j.ucv/10:null)});
  while(hist.length && now-hist[0].t>WIN_MS) hist.shift();
  if(!paused && now-chartT>250){ chartT=now; drawAll(); }
}

function seriesSet(s){
  series=s;
  try{ localStorage.setItem('chartSeries',s); }catch(e){}
  var wr=$('wrapRpm'), wc=$('wrapCur');
  if(wr) wr.classList.toggle('hide', s==='cur' || s==='volt');
  if(wc) wc.classList.toggle('hide', s==='rpm' || s==='volt');
  var wv=$('wrapVolt');
  if(wv) wv.classList.toggle('hide', !(s==='volt' || s==='all'));
  var b=document.querySelectorAll('[data-series]');
  for(var i=0;i<b.length;i++) b[i].classList.toggle('on', b[i].dataset.series===s);
  drawAll();
}

function setPause(p){
  paused=!!p;
  try{ localStorage.setItem('chartPaused', paused?'1':'0'); }catch(e){}
  var b=$('pauseBtn');
  if(b){ b.textContent=paused?'Продолжить':'Пауза'; b.classList.toggle('on',paused); }
  if(!paused) drawAll();
}

function drawAll(){
  if($('grRun') && $('grRun').checked && !lastOn){
    var cs=['chRpm','chCur','chVolt'];
    for(var i=0;i<cs.length;i++){ var c=$(''+cs[i]); if(c){ var g=c.getContext('2d'); g.clearRect(0,0,c.width,c.height); } }
    return;
  }
  if(series!=='cur' && series!=='volt') drawChart('chRpm','r','rs','#39d3a4','rgba(57,211,164,.55)','об/мин',0,100);
  if(series!=='rpm' && series!=='volt') drawChart('chCur','a',null,'#f2b73c','rgba(242,183,60,.55)','А',2,0.1);
  if(series==='volt' || series==='all') drawChart('chVolt','uv','vc','#7aa7ff','rgba(122,167,255,.55)','В',1,10);
}

function drawChart(id,k1,k2,col,colDash,unit,dec,minMax){
  var c=$(id); if(!c) return;

  var dpr=window.devicePixelRatio||1;
  var w=c.clientWidth||600, h=c.clientHeight||140;
  if(c.width!==Math.round(w*dpr)||c.height!==Math.round(h*dpr)){
    c.width=Math.round(w*dpr); c.height=Math.round(h*dpr);
  }

  var g=c.getContext('2d');
  g.setTransform(dpr,0,0,dpr,0,0);
  g.clearRect(0,0,w,h);

  var top=8, bottom=h-22;

  g.strokeStyle='#1b232e'; g.lineWidth=1;
  for(var i=0;i<=4;i++){
    var y=top+(bottom-top)*i/4;
    g.beginPath(); g.moveTo(0,y); g.lineTo(w,y); g.stroke();
  }

  g.fillStyle='#8b98a9'; g.font='10px system-ui';
  g.fillText('-60 с',2,h-6);
  g.textAlign='right'; g.fillText('сейчас',w-2,h-6); g.textAlign='left';

  var now=Date.now(), t0=now-WIN_MS, pts=[];
  for(var i=0;i<hist.length;i++) if(hist[i].t>=t0) pts.push(hist[i]);

  if(pts.length<2) return;

  var m=minMax;
  for(var i=0;i<pts.length;i++){
    if(pts[i][k1]!==null && pts[i][k1]!==undefined && pts[i][k1]>m) m=pts[i][k1];
    if(k2 && pts[i][k2]!==null && pts[i][k2]!==undefined && pts[i][k2]>m) m=pts[i][k2];
  }
  m*=1.15;

  function X(t){ return w*(t-t0)/WIN_MS; }
  function Y(v){ return bottom-(bottom-top)*Math.min(1,v/m); }

  function trace(key,color,dash){
    g.strokeStyle=color; g.lineWidth=1.6; g.setLineDash(dash?[4,3]:[]);
    g.beginPath(); var started=false;
    for(var i=0;i<pts.length;i++){
      var v=pts[i][key];
      if(v===null||v===undefined){ started=false; continue; }
      var px=X(pts[i].t), py=Y(v);
      if(started) g.lineTo(px,py); else { g.moveTo(px,py); started=true; }
    }
    g.stroke(); g.setLineDash([]);
  }

  if(k2) trace(k2,colDash,true);
  trace(k1,col,false);

  g.fillStyle='#8b98a9'; g.font='10px system-ui';
  g.fillText('до '+m.toFixed(dec)+' '+unit, 6, 12);
}

async function info(){
  try{
    var j=await (await fetch('/api/info',{cache:'no-store'})).json();
    var wifi='Wi-Fi: '+j.mode+' · точка '+j.apip;
    if(j.mode==='AP+STA') wifi += (j.staip ? (' · сеть '+j.staip) : ' · STA нет связи');
    if(j.clients) wifi += ' · клиентов '+j.clients;
    if(j.rssi) wifi += ' · '+j.rssi+' dBm';
    $('stWifi').textContent=wifi;
    $('stWifi').className='chip '+(j.sta?'ok':'');
    if(j.fw && $('sFwEsp')) $('sFwEsp').textContent=j.fw;
    lastCl=j.cl||'';
    lastUp=j.up||0;
    $('cnt').textContent='кадры '+j.frames+' · битых '+j.bad+' · мост '+(j.bridge?'да':'—')+' · команд '+j.cmd+(j.fw?(' · панель '+j.fw):'')+(j.vs?(' · RV '+j.vr):'')+(j.cl?(' · '+j.cl):'');
  }catch(e){}
}

function rvSend(v){ window.rvLockT=Date.now(); cmd('RV'+v); }
$('rvGo').onclick=function(){ rvSend($('rv').value); };
$('rvMode').onclick=function(){ rvSend($('rv').value); };
    if($('calAt'))$('calAt').onclick=function(){cmd('AT');};
    if($('calAx'))$('calAx').onclick=function(){cmd('AX');};
    if($('calAs'))$('calAs').onclick=function(){ if(st&&st.on){ $('calOut').textContent='AS: сначала остановите мотор'; return; } cmd('AS'); $('calOut').textContent='AS: отправлено, ждём…'; setTimeout(function(){ $('calOut').textContent=(st&&st.sok)?'AS: сохранено во Flash':'AS: не сохранилось (нет PASS или Flash)'; },1500); };
    if($('calRep'))$('calRep').onclick=async function(){ $('calOut').textContent='…'; if(!(await cmd('AR'))){ $('calOut').textContent='AR: нет связи'; return; } var t0=Date.now(); while(Date.now()-t0<3000){ await new Promise(function(rr){setTimeout(rr,150);}); try{ var rc=await fetch('/api/cal',{cache:'no-store'}); var ag=Number(rc.headers.get('X-Cal-Age')); var tx=await rc.text(); if(rc.ok && tx!=='{}' && tx.length>2 && Number.isFinite(ag) && ag<=3000){ $('calOut').textContent=tx; return; } }catch(e){} } $('calOut').textContent='нет свежего отчёта'; };
/* Пока палец на ползунке и 2,5 с после, кадр его не перебивает —
   иначе значение откатывалось к потенциометру, и «Задать» отправлял
   старое число (проблема 17.11). */
$('rv').addEventListener('pointerdown',function(){ window.rvLockT=Date.now(); });
$('rv').addEventListener('input',function(){ window.rvLockT=Date.now(); });
/* Слайдер задание НЕ отправляет: уставку ставит только кнопка «Задать».
   Любое случайное движение (колесо, скролл, касание при прокрутке) больше
   не может «уронить» задание — записи 17.08, 15.16, 15.44. */
$('rangeGo').onclick=function(){
  var l=parseInt($('rl').value,10), h=parseInt($('rh').value,10);
  if(isNaN(l)||isNaN(h)) return;
  if(h-l<100){ addLog('\u2715 RL и RH должны различаться не меньше чем на 100'); return; }
  /* Прошивка сверяет RL с текущим RH и RH с текущим RL, поэтому сначала
     расширяем диапазон, а потом сужаем — иначе команда отвергнется молча. */
  var curL = (st && st.rlo) ? st.rlo : 30;
  if(l < curL){ cmd('RL'+l); cmd('RH'+h); }
  else        { cmd('RH'+h); cmd('RL'+l); }
};
$('pidGo').onclick=function(){
  var L=[], v, m=[['kp','KP','kpu'],['ki','KI','kiu'],['kd','KD','kdu']];
  for(var i=0;i<m.length;i++){
    v=parseFloat($(m[i][0]).value);
    if(isNaN(v)) continue;
    v=Math.max(0,Math.min(10000,Math.round(v)));
    L.push({c:m[i][1]+v, want:v, get:gf(m[i][2])});
  }
  commit(L);
};
$('olOn').onclick=function(){ cmd('OL1'); };
$('olOff').onclick=function(){ cmd('OL0'); };
$('opGo').onclick=function(){
  var v=+$('op').value;
  if(!isNaN(v)) cmd('OP'+Math.max(0,Math.min(900,Math.round(v))));
};
$('ot').addEventListener('change',function(){ cmd('OT'+(this.checked?1:0)); });
$('tqOn').onclick=function(){ cmd('TQ1'); };
$('tqOff').onclick=function(){ cmd('TQ0'); };
$('tqGo').onclick=function(){
  var L=[], v, n, i;
  var m=[['tc','TC','tcap'],['tb','TB','tband'],['tz','TZ','tdz'],
         ['tr','TR','trate'],['ts','TS','thold']];
  for(i=0;i<m.length;i++){
    v=parseInt($(m[i][0]).value,10);
    if(!isNaN(v)) L.push({c:m[i][1]+v, want:v, get:gf(m[i][2])});
  }
  /* TM и TF вводятся в амперах, а прошивка ждёт отсчёты АЦП */
  var tm=parseFloat($('tm').value), tf=parseFloat($('tf').value);
  if(tm>=0){ n=Math.min(3000,Math.round(tm*icnt())); L.push({c:'TM'+n, want:n, get:gf('timax'), tol:2}); }
  if(tf>=0){ n=Math.min(1000,Math.round(tf*icnt())); L.push({c:'TF'+n, want:n, get:gf('tfloor'), tol:2}); }
  commit(L);
};

/* --- зоны: таблица строится под 6 зон прошивки (ZONES_N) --- */
var ZROWS=6;
(function(){
  var tb=$('ztab').tBodies[0];
  for(var n=0;n<ZROWS;n++){
    var tr=document.createElement('tr');
    tr.innerHTML='<td>'+(n+1)+'</td>'+
      '<td><input type="number" id="z'+n+'r" min="30" max="12000" step="10"></td>'+
      '<td><input type="number" id="z'+n+'p" min="0" max="10000" step="1"></td>'+
      '<td><input type="number" id="z'+n+'i" min="0" max="10000" step="1"></td>'+
      '<td><input type="number" id="z'+n+'d" min="0" max="10000" step="1"></td>';
    tb.appendChild(tr);
  }
})();

function fillZones(a){
  for(var n=0;n<ZROWS && n<a.length;n++){
    setVal('z'+n+'r',a[n][0]); setVal('z'+n+'p',a[n][1]);
    setVal('z'+n+'i',a[n][2]); setVal('z'+n+'d',a[n][3]);
  }
}

async function pullZones(){
  try{
    var r=await fetch('/api/zones?t='+Date.now(),{cache:'no-store'});
    var j=await r.json();
    if(j && j.zones){ fillZones(j.zones); addLog('зоны: '+j.zones.length+' шт.'); }
    else addLog('зоны: пусто — нажмите «Выгрузить»');
  }catch(e){ addLog('\u2715 зоны не получены'); }
}

$('zdBtn').onclick=function(){
  /* ZD теперь идёт очередью: читаем кадр только после того, как он ушёл */
  cmd('ZD').then(function(){
    setTimeout(pullZones,500);
    setTimeout(pullZones,1200);
  });
};

/* --- журнал аварий: STM32 отдаёт его на EL, ESP держит кадр, панель
       забирает по /api/tlog и рисует таблицей --- */
function fillTlog(a){
  var el=$('tlogBody'); if(!el) return;
  if(!a || !a.length){ el.innerHTML='<tr><td colspan="5" style="opacity:.6">аварий не было</td></tr>'; return; }
  el.innerHTML=a.map(function(e){
    var nm=(typeof TRIP!=='undefined' && TRIP[e.c])?TRIP[e.c]:('код '+e.c);
    return '<tr><td>'+nm+'</td><td>'+(e.ms/1000).toFixed(1)+' с</td><td>'+e.r+'</td><td>'+(e.i/icnt()).toFixed(2)+' А</td><td>'+(e.d/10).toFixed(1)+' %</td></tr>';
  }).join('');
}

async function pullTlog(){
  try{
    var r=await fetch('/api/tlog?t='+Date.now(),{cache:'no-store'});
    var j=await r.json();
    if(j && j.tlog){ fillTlog(j.tlog); addLog('журнал: '+j.tlog.length+' записей'); }
    else addLog('журнал: пусто — нажмите «Запросить»');
  }catch(e){ addLog('\u2715 журнал не получен'); }
}

$('elBtn').onclick=function(){
  cmd('EL').then(function(){
    setTimeout(pullTlog,500);
    setTimeout(pullTlog,1200);
  });
};
$('zGo').onclick=function(){
  for(var n=0;n<ZROWS;n++){
    var r=$('z'+n+'r').value, p=$('z'+n+'p').value, i=$('z'+n+'i').value, d=$('z'+n+'d').value;
    if(r!=='') cmd('Z'+n+'R'+Math.round(r));
    if(p!=='') cmd('Z'+n+'P'+Math.round(p));
    if(i!=='') cmd('Z'+n+'I'+Math.round(i));
    if(d!=='') cmd('Z'+n+'D'+Math.round(d));
  }
};

/* --- терминал: любые команды из белого списка и запись телеметрии в CSV --- */
var termLines=[], csvRows=[], csvOn=false;

function termLog(s){
  termLines.push(new Date().toLocaleTimeString()+'  '+s);
  if(termLines.length>80) termLines.shift();
  $('termOut').textContent=termLines.join('\n');
  $('termOut').scrollTop=1e6;
}

$('termIn').addEventListener('keydown',function(e){
  if(e.key==='Enter') $('termGo').click();
});

$('termGo').onclick=function(){
  var v=$('termIn').value.trim();
  if(!v) return;
  cmd(v); termLog('\u2192 '+v);
  $('termIn').value='';
};

$('csvBtn').onclick=function(){
  if(!csvOn){
    csvOn=true; csvRows=[];
    $('csvBtn').textContent='Стоп и скачать'; $('csvBtn').classList.add('on');
    termLog('запись CSV начата');
    return;
  }
  csvOn=false;
  $('csvBtn').textContent='Записать CSV'; $('csvBtn').classList.remove('on');
  var head='t,rpm,rpm_set,renc,eq,cur_a,rms_a,duty_pct,trip,iref_a,cl_a,limit,bst,pot,on,ul,prot,tq,ol,auto,kpu,kiu,kdu,kpm,kdm,bk,bki,bkd,cikp,ciki,th,rr,pl,thp,thf,tht,thi,eg,eok,ew,eper,eage,emed,eglt,egls,eglw,egla,ereason,esp,eduty,ovr,fr,fd,sl,ss,ru,rd,bt,cls_a,cn_a,tcap,tband,tdz,trate,timax_a,tfloor_a,thold,kp,ki,kd,tqp,up,on_sw,tg,rmp,rs,rn,ht,soft,ecnt,mfw,swant_a,sint,wp_a,ff_a,tfr,uok,ubs,wtx,wdr,nc,nt,nm,kl,cmd\n';
  var blob=new Blob([head+csvRows.join('')],{type:'text/csv;charset=utf-8'});
  var a=document.createElement('a');
  a.href=URL.createObjectURL(blob);
  a.download='telemetry-'+new Date().toISOString().slice(0,19).replace(/[:T]/g,'-')+'.csv';
  document.body.appendChild(a); a.click(); document.body.removeChild(a);
  termLog('CSV: '+csvRows.length+' строк');
};
$('fastBtn').onclick=function(){
  if(!window.fastRows){ cmd('FT'); termLog('запрос быстрого следа срыва'); return; }
  var rows=window.fastRows;
  var head='n,rpm,renc,duty_pm,i_cnt,iref_cnt\n';
  var s='';
  for(var k=0;k<rows.length;k++){ s+=k+','+rows[k].join(',')+'\n'; }
  var blob=new Blob([head+s],{type:'text/csv;charset=utf-8'});
  var a=document.createElement('a');
  a.href=URL.createObjectURL(blob);
  a.download='fast-'+new Date().toISOString().slice(0,19).replace(/[:T]/g,'-')+'.csv';
  document.body.appendChild(a); a.click(); document.body.removeChild(a);
  termLog('след срыва: '+rows.length+' строк');
};
$('smoothGo').onclick=function(){
  var L=[], v, i;
  var m=[['ss','SS','ss'],['ru','RU','ru'],['rd','RD','rd'],['uv','UV','uv']];
  for(i=0;i<m.length;i++){
    v=parseInt($(m[i][0]).value,10);
    if(!isNaN(v)) L.push({c:m[i][1]+v, want:v, get:gf(m[i][2])});
  }
  v=parseInt($('pz').value,10);
  if(!isNaN(v)) L.push({c:'P'+v});        /* P в кадре нет — без сверки */
  commit(L);
};
$('nc').onchange=function(){ cmd('NC'+(this.checked?1:0)); };

$('adGo').onclick=function(){ var v=parseFloat($('ad').value); if(v>=0) cmd('AD'+Math.round(v*1000)); };

$('advGo').onclick=function(){
  var L=[], v, i;
  var m=[['fr','FR','fr'],['fd','FD','fd'],['sl','SL','sl'],['ew','EW','ew'],['cp','CP','cikp'],
         ['ci','CI','ciki'],['nt','NT','nt'],['nm','NM','nm'],['bt','BT','bt']];
  for(i=0;i<m.length;i++){
    v=parseInt($(m[i][0]).value,10);
    if(isNaN(v)) continue;
    /* BT 1..99 прошивка не принимает — сверять нечего */
    if(m[i][0]==='bt' && v>0 && v<100) L.push({c:'BT'+v});
    else L.push({c:m[i][1]+v, want:v, get:gf(m[i][2])});
  }
  /* CL и CN вводятся в амперах, а прошивка ждёт отсчёты АЦП */
  var cl=parseFloat($('clv').value), cn=parseFloat($('cnv').value);
  if(cl>0){ v=Math.round(cl*icnt()); L.push({c:'CL'+v, want:v, get:gf('cls'), tol:2}); }
  if(cn>0){ v=Math.round(cn*icnt()); L.push({c:'CN'+v, want:v, get:gf('cn'), tol:2}); }
  /* DL — предел скважности в процентах, 0 = ограничение снято */
  var dl=parseFloat($('dlv').value);
  if(!isNaN(dl) && dl>=0){ v=Math.round(dl); L.push({c:'DL'+v, want:v, get:gf('dl')}); }
  commit(L);
};

$('mt').addEventListener('change',function(){ cmd('MT'+this.value); });
$('modelGo').onclick=function(){
  var m=[['mk','MK'],['mi','MI'],['md','MD']];
  for(var i=0;i<m.length;i++){
    var v=$(m[i][0]).value;
    if(v!=='') cmd(m[i][1]+v);
  }
  cmd('MF'+($('mf').checked?1:0));
  cmd('MR'+($('mr').checked?1:0));
  cmd('MQ'+($('mq').checked?1:0));
  cmd('MT'+$('mt').value);
};

document.addEventListener('click',function(e){
  var s=e.target.closest('[data-series]');
  if(s){ seriesSet(s.dataset.series); return; }
  if(e.target.closest('#pauseBtn')) setPause(!paused);
});

function applyCal(){
  var s=parseFloat($('shunt').value), g=parseFloat($('gain').value);
  if(!(s>0)||!(g>0)) return;
  SHUNT=s; GAIN=g;
  try{ localStorage.setItem('shunt',String(s)); localStorage.setItem('gain',String(g)); }catch(e){}
  $('chartInfo').textContent='1 А = '+Math.round(icnt())+' отсч.';
  syncAmpLimits();
  drawAll();
}
function syncAmpLimits(){
  var ic=icnt();
  $('tm').max=(3000/ic).toFixed(2);
  $('tf').max=(1000/ic).toFixed(2);
}
$('shunt').value=SHUNT;
$('gain').value=GAIN;
syncAmpLimits();
$('shunt').addEventListener('change',applyCal);
$('gain').addEventListener('change',applyCal);
$('chartInfo').textContent='1 А = '+Math.round(icnt())+' отсч.';

seriesSet(series);
setPause(paused);

/* Период опроса: STM32 отдаёт кадры 5 Гц (200 мс), поэтому чаще 200 мс
   опрашивать бессмысленно — половина запросов вернёт тот же кадр и только
   нагрузит HTTP-сервер. 300 мс по умолчанию: меньше запросов, спокойнее
   Wi-Fi. Выбор запоминается в браузере. */
var pollMs=parseInt(localStorage.getItem('pollMs'),10);
if(pollMs!==150&&pollMs!==200&&pollMs!==300) pollMs=300;
$('pollRate').value=String(pollMs);
var pollTimer=setInterval(poll,pollMs);
$('pollRate').addEventListener('change',function(){
  pollMs=parseInt(this.value,10)||300;
  try{ localStorage.setItem('pollMs',String(pollMs)); }catch(e){}
  clearInterval(pollTimer);
  pollTimer=setInterval(poll,pollMs);
});
setInterval(info,5000);
function modFmt(v,d){return (v===undefined||v===null||isNaN(v))?'—':Number(v).toFixed(d)}
/* --- Блок «Модель» ---------------------------------------------------- */
var cfgAsked=false, modDirty=false;
function modLbl(id,out){ var r=$(id),o=$(out); if(!r||!o) return;
  var f=function(){ o.textContent=r.value; if(id==='eiR'){ o.style.color=(Number(r.value)<300)?'#ff6b6b':''; } };
  r.oninput=f; r.addEventListener('input',function(){ modDirty=true; }); f(); }
modLbl('euR','euV'); modLbl('eiR','eiV'); modLbl('ukR','ukV'); modLbl('uhR','uhV'); modLbl('clR','clV');
var hvPend=false;
function modAsk(){ window.cfg=null; window.cfgT=0; window.cfgAsk=Date.now(); return cmd('CG'); }
window.modFreeze=function(on){
  ['ukR','uhR','clR','mtS','uoS','modBase','modBal','modFast','modReset'].forEach(function(id){
    var e=$(id); if(e) e.disabled=!!on; });
  var m=$('modMsg');
  if(m){ if(on) m.textContent='мотор вращается: доступны только EU/EI/ED';
         else if(/мотор вращается/.test(m.textContent)) m.textContent='—'; }
};
window.onCfg=function(c){
  window.cfg=c; window.cfgT=Date.now(); window.clRaw=c.cl;
  if(c.hv!==undefined){
    $('hvChk').checked=!!c.hv;
    if(hvPend){ hvPend=false;
      $('modMsg').textContent='HV подтверждён прошивкой: '+(c.hv?'вкл':'выкл'); }
  }
  if(modDirty) return;
  $('euR').value=c.eu; $('eiR').value=c.ei; $('ukR').value=c.uk; $('uhR').value=c.uh;
  $('clR').value=(c.cl/834).toFixed(2);
  $('edS').value=c.ed; $('mtS').value=c.mt; $('uoS').value=c.uo;
  if(c.hv!==undefined) $('hvChk').checked=!!c.hv;
  ['euR','eiR','ukR','uhR','clR'].forEach(function(id){ var e=$(id); if(e) e.dispatchEvent(new Event('input')); });
  modDirty=false;
};
function modClCnt(){
  var v=+$('clR').value, raw=window.clRaw;
  if(raw!==undefined && Math.abs(v-raw/834)<0.005) return raw;
  return Math.round(v*834);
}
async function modApply(){
  var eu=+$('euR').value, ei=+$('eiR').value;
  var uk=+$('ukR').value, uh=+$('uhR').value;
  var cl=modClCnt();
  var ed=$('edS').value, mt=$('mtS').value, uo=$('uoS').value;
  var on=!!(st&&st.on);
  if(ei<300 && !confirm('EI='+ei+' мс ниже 300: на холостых была болтанка 2800–3330 об/мин. Применить?')) return;
  var list=['EU'+eu,'EI'+ei,'ED'+ed];
  if(!on) list=list.concat(['UK'+uk,'UH'+uh,'CL'+cl,'MT'+mt,'UO'+uo]);
  window.cfg=null; window.cfgT=0;
  $('modMsg').textContent='отправляю: '+list.join(' ');
  var sent=[], failed=null;
  for(var i=0;i<list.length;i++){
    var okq=await cmd(list[i]);
    if(!okq){ failed=list[i]; break; }
    sent.push(list[i]);
    await new Promise(function(r){setTimeout(r,60)});
  }
  if(failed){ $('modMsg').textContent='частично: '+sent.join(' ')+' · не принято '+failed; return; }
  modDirty=false;
  var okc=await modAsk();
  $('modMsg').textContent=okc?'отправлено — читаю подтверждение…':'нет связи: CG не ушёл';
  setTimeout(modVerify,800);
}
function modVerify(){
  var c=window.cfg;
  if(!c || !window.cfgAsk || (window.cfgT||0)<=window.cfgAsk){
    $('modMsg').textContent='нет свежего кадра cfg — не подтверждено'; return; }
  var bad=[];
  if(c.eu!==+$('euR').value) bad.push('EU');
  if(c.ei!==+$('eiR').value) bad.push('EI');
  if(c.uk!==+$('ukR').value) bad.push('UK');
  if(c.uh!==+$('uhR').value) bad.push('UH');
  if(c.cl!==modClCnt()) bad.push('CL');
  if(String(c.ed)!==$('edS').value) bad.push('ED');
  if(String(c.mt)!==$('mtS').value) bad.push('MT');
  if(String(c.uo)!==$('uoS').value) bad.push('UO');
  $('modMsg').textContent = bad.length ? ('не подтверждено: '+bad.join(', ')+' — повторите') : 'подтверждено прошивкой';
}
function modProf(eu,ei,ed){ $('euR').value=eu; $('eiR').value=ei; $('edS').value=ed;
  $('euR').dispatchEvent(new Event('input')); $('eiR').dispatchEvent(new Event('input'));
  modDirty=true;
  $('modMsg').textContent='профиль применён к ползункам — нажмите «Применить»'; }
$('modGo').onclick=modApply;
$('modBase').onclick=function(){ modProf(355,355,'1'); };
$('modBal').onclick=function(){ modProf(300,300,'0'); };
$('modFast').onclick=function(){ if(confirm('250/250/ED1 ускоряет реакцию и может вызвать болтанку. Заполнить ползунки?')) modProf(250,250,'1'); };
$('modReset').onclick=function(){ modProf(355,355,'1'); $('ukR').value=1480; $('uhR').value=600; $('clR').value=2.40; $('mtS').value='0'; $('uoS').value='1';
  ['euR','eiR','ukR','uhR','clR'].forEach(function(id){ var e=$(id); if(e) e.dispatchEvent(new Event('input')); }); modDirty=true; };
$('hvChk').onchange=function(){ window.cfg=null; hvPend=true;
  try{ localStorage.setItem('hv',this.checked?'1':'0'); }catch(e){}
  cmd(this.checked?'HV1':'HV0');
  $('modMsg').textContent=(this.checked?'HV1 отправлен':'HV0 отправлен')+' — проверяю по кадру…';
  setTimeout(modAsk,400); };
try{ if(localStorage.getItem('hv')==='1') $('hvChk').checked=true; }catch(e){}
if($('hvChk').checked){ cmd('HV1'); hvPend=true; setTimeout(modAsk,600); }
var huntDirty=false, huntSavePending=false;
function huntAsk(){ window.hg=null; return cmd('HG'); }
window.onHg=function(j){
  var a=j.hg||[];
  if(!huntDirty){
    for(var i=0;i<21;i++){ var e=$('h'+i); if(e&&a[i]!==undefined) e.value=a[i]; }
  }
  if($('h21')&&a[21]!==undefined) $('h21').checked=!!a[21];
  if(huntSavePending){
    huntSavePending=false;
    $('huntMsg').textContent=j.save?('сохранено · CRC '+j.crc):'сохранение отклонено';
  } else if(!huntDirty){
    $('huntMsg').textContent='профиль из прошивки';
  }
};
for(var hi=0;hi<=21;hi++){
  (function(id){ var he=$(id); if(he){ he.addEventListener('input',function(){ huntDirty=true; }); } })('h'+hi);
}
$('huntGet').onclick=function(){ huntDirty=false; huntAsk(); $('huntMsg').textContent='читаю профиль…'; };
$('huntApply').onclick=async function(){
  var list=[];
  for(var i=0;i<21;i++){ var e=$('h'+i); if(e) list.push('HS'+i+','+parseInt(e.value,10)); }
  list.push($('h21').checked?'HV1':'HV0');
  for(var k=0;k<list.length;k++){
    var ok=await cmd(list[k]);
    if(!ok){ $('huntMsg').textContent='не отправлено: '+list[k]; return; }
    await new Promise(function(r){setTimeout(r,40)});
  }
  huntDirty=false;
  $('huntMsg').textContent='отправлено — читаю подтверждение';
  setTimeout(huntAsk,300);
};
$('huntSave').onclick=async function(){
  huntSavePending=true;
  var ok=await cmd('w');
  if(!ok){ huntSavePending=false; $('huntMsg').textContent='сохранение не принято'; return; }
  $('huntMsg').textContent='сохраняю Flash…';
  setTimeout(huntAsk,700);
};
$('huntReset').onclick=async function(){
  var ok=await cmd('HD');
  if(!ok){ $('huntMsg').textContent='сброс не принят'; return; }
  huntSavePending=true; huntDirty=false;
  $('huntMsg').textContent='сбрасываю профиль…';
  setTimeout(huntAsk,800);
};

poll(); info(); drawAll();
window.addEventListener('resize',drawAll);
</script>
</body>
</html>)HTML";

/* ==========================================================================
 *  МОСТ UART -> TCP
 *  Копим строку целиком: пропуск кадра лучше, чем кадр, разорванный
 *  посередине (тюнер тогда ругается на JSON).
 * ========================================================================== */

static bool bridgeConnected()
{
  return bridgeCli.connected();
}

static void bridgeFlush()
{
  if (stageLen == 0) return;

  if (bridgeConnected())
  {
    int space = bridgeCli.availableForWrite();
    if (space >= (int)stageLen)
    {
      bridgeCli.write((const uint8_t *)stage, stageLen);
      bridgeBytes += stageLen;
    }
    else
    {
      bridgeDrops++;          /* клиент не успевает — теряем кадр целиком */
    }
  }
  stageLen = 0;
}

static void bridgeFeed(const uint8_t *p, size_t n)
{
  if (!bridgeConnected()) { stageLen = 0; return; }

  for (size_t i = 0; i < n; i++)
  {
    stage[stageLen++] = p[i];
    if (p[i] == '\n' || stageLen >= FRAME_MAX) bridgeFlush();
  }
}

/* ==========================================================================
 *  СБОРКА JSON-КАДРА ДЛЯ ПАНЕЛИ
 *
 *  В телеметрии нет строк — только числа и массивы, поэтому хватает счёта
 *  фигурных скобок. Мусор и O-кадры (бинарные) просто не дают кадра.
 * ========================================================================== */

static void publishFrame()
{
  fbuf[flen] = '\0';
  uint32_t now = millis();
  /* Максимальный разрыв между принятыми кадрами: по нему видно, рвётся ли
     линия. Показывается в /api/info как gap, мс. */
  if (lastFrameMs != 0u)
  {
    uint32_t g = now - lastFrameMs;
    if (g > frameGapMax) frameGapMax = g;
  }
  memcpy(lastFrame, fbuf, (size_t)flen + 1u);
  lastLen     = flen;
  lastFrameMs = now;
  framesOk++;
  fpsCount++;
}

static void frameFeed(const uint8_t *p, size_t n)
{
  for (size_t i = 0; i < n; i++)
  {
    char c = (char)p[i];

    /* Кадр «завис»: в потоке потерялся байт-закрывашка, и разбор копит
       следующие кадры в один — панель замирает на секунды. Живой кадр
       приходит за ~50 мс, поэтому 400 мс — верный признак брака. */
    if (depth != 0 && (millis() - frameStartMs) > 400u)
    {
      depth = 0; flen = 0; framesBad++;
    }

    if (depth == 0)
    {
      if (c == '{') { fbuf[0] = c; flen = 1; depth = 1; frameStartMs = millis(); }
      continue;
    }

    if (flen >= (FRAME_MAX - 1))
    {
      depth = 0; flen = 0; framesBad++;   /* кадр длиннее буфера — брак */
      continue;
    }

    fbuf[flen++] = c;

    if (c == '{') depth++;
    else if (c == '}')
    {
      depth--;
      if (depth == 0)
      {
        fbuf[flen] = '\0';
        /* ZD отдаёт {"zones":[[...],...]} — это не телеметрия: если пустить
           её в lastFrame, панель на один опрос потеряет обороты. Держим отдельно. */
        if (flen > 9 && strncmp(fbuf, "{\"zones\":", 9) == 0)
        {
          memcpy(zoneFrame, fbuf, (size_t)flen + 1u);
          zoneLen = flen;
          zoneMs  = millis();
        }
        /* EL отдаёт {"tlog":[{...},...]} — журнал аварий, тоже мимо телеметрии */
        else if (flen > 8 && strncmp(fbuf, "{\"tlog\":", 8) == 0)
        {
          memcpy(tlogFrame, fbuf, (size_t)flen + 1u);
          tlogLen = flen;
          tlogMs  = millis();
        }
        else if (flen > 8 && strncmp(fbuf, "{\"cal\":{", 8) == 0)
        {
          memcpy(calFrame, fbuf, (size_t)flen + 1u);
          calLen = flen;
          calMs  = millis();
        }
        else publishFrame();
      }
    }
  }
}

/* ==========================================================================
 *  КОМАНДЫ
 * ========================================================================== */

static void linkSend(const String &c)
{
  Serial.write((const uint8_t *)c.c_str(), c.length());
  Serial.write('\n');
  cmdsSent++;
}

static bool digitsOnly(const char *p, size_t n)
{
  if (n == 0 || n > 7) return false;
  for (size_t i = 0; i < n; i++)
    if (p[i] < '0' || p[i] > '9') return false;
  return true;
}

/* Белый список команд из Core/Src/mc_cmd.c. Всё остальное — 400.
   Смысл не в защите от «хакера» (сеть локальная), а в том, чтобы опечатка
   в URL не отправила в моторный контроллер случайную строку. */
static bool cmdAllowed(const String &c)
{
  const char *s = c.c_str();
  size_t n = c.length();

  if (n < 1 || n > 128) return false;
  for (size_t i = 0; i < n; i++)
    if (s[i] < 0x21 || s[i] > 0x7e) return false;   /* без пробелов и управляющих */

  /* ML<11 чисел через запятую>: пары (ток, kФ) + R, мОм. Строка длинная,
     поэтому разбираем её до общей проверки цифр. */
  if (n > 2 && s[0] == 'M' && s[1] == 'L')
  {
    size_t cnt = 0, len = 0;
    for (size_t i = 2; i <= n; i++)
    {
      if (i == n || s[i] == ',')
      {
        if (len == 0 || len > 7) return false;
        for (size_t k = i - len; k < i; k++)
          if (s[k] < '0' || s[k] > '9') return false;
        cnt++; len = 0;
      }
      else { len++; if (len > 7) return false; }
    }
    return cnt == 11;
  }

  if (n == 1)
    return (s[0] == 'j' || s[0] == 'o' || s[0] == 'a' || s[0] == 'm' ||
            s[0] == 'r' || s[0] == 's' || s[0] == 'w' ||
            (s[0] >= '0' && s[0] <= '3'));

  /* HS<index>,<value> — одна запятая и только цифры. */
  if (n > 3 && s[0] == 'H' && s[1] == 'S')
  {
    size_t comma = 0;
    for (size_t i = 2; i < n; i++)
      if (s[i] == ',') { comma = i; break; }
    if (comma == 0 || comma == 2 || comma == n - 1) return false;
    for (size_t i = 2; i < n; i++)
      if (i != comma && (s[i] < '0' || s[i] > '9')) return false;
    return true;
  }

  static const char *WORD[] = { "ON", "OF", "HB", "RP", "PG", "RS", "ZD", "ZR", "ZP", "CF", "EL", "FT" };
  for (size_t i = 0; i < sizeof(WORD) / sizeof(WORD[0]); i++)
    if (c == WORD[i]) return true;

  static const char *NUM[] = {
    "KP", "KI", "KD", "SS", "RU", "RD", "RV", "RL", "RH",
    "TE", "ME", "HW", "AD", "EW", "TL", "BT", "OL", "UL", "NC", "NT", "NM", "OP", "OT", "TQ", "TC", "TB", "TZ",
    "TR", "TM", "TF", "TS", "CP", "CI", "CL", "CN", "DL", "FR", "FD", "SL",
    "WE", "P"
  };
  };
  for (size_t i = 0; i < sizeof(NUM) / sizeof(NUM[0]); i++)
  {
    size_t L = strlen(NUM[i]);
    if (n > L && strncmp(s, NUM[i], L) == 0 && digitsOnly(s + L, n - L)) return true;
  }

  /* Z<n>P/I/D/R<значение> — таблица зон */
  if (n >= 4 && s[0] == 'Z' && s[1] >= '0' && s[1] <= '5' &&
      (s[2] == 'P' || s[2] == 'I' || s[2] == 'D' || s[2] == 'R') &&
      digitsOnly(s + 3, n - 3))
    return true;

  return false;
}

/* ==========================================================================
 *  ПРИЁМ ИЗ UART
 * ========================================================================== */

static uint8_t chunk[256];

static void uartPump()
{
  /* Таймаут кадра проверяем и здесь: если loop() подвис, а в буфере лежит
     недобранный кадр, его надо бросить до чтения, иначе он «съест» новый. */
  if (depth != 0 && (millis() - frameStartMs) > 400u)
  {
    depth = 0; flen = 0; framesBad++;
  }

  int avail = Serial.available();

  while (avail > 0)
  {
    size_t want = (avail > (int)sizeof(chunk)) ? sizeof(chunk) : (size_t)avail;
    size_t got  = Serial.readBytes((char *)chunk, want);
    if (got == 0) break;

    bridgeFeed(chunk, got);
    frameFeed(chunk, got);
    bytesRx += got;

    avail = Serial.available();
  }
}

/* ==========================================================================
 *  TCP-МОСТ: приём команд
 * ========================================================================== */

static void tcpFlush(bool addNewline)
{
  if (tcpLen == 0) return;
  Serial.write(tcpBuf, tcpLen);
  if (addNewline) Serial.write('\n');

  /* Журнал: строки, пришедшие по TCP-мосту (порт 23), с префиксом T:.
     Так видно, не шлёт ли RV кто-то мимо веб-панели. */
  char tmp[24];
  size_t k = (tcpLen < sizeof(tmp) - 1u) ? tcpLen : sizeof(tmp) - 1u;
  memcpy(tmp, tcpBuf, k);
  tmp[k] = 0;
  for (size_t i = 0; tmp[i]; i++)
    if (tmp[i] == '\r' || tmp[i] == '\n') tmp[i] = ' ';
  snprintf(cmdLog[cmdLogPos], sizeof(cmdLog[0]), "T:%s", tmp);
  cmdLogMs[cmdLogPos] = millis();
  cmdLogPos = (uint8_t)((cmdLogPos + 1) % 6);

  cmdsSent++;
  tcpLen = 0;
}

static void tcpFeed(const uint8_t *p, size_t n)
{
  for (size_t i = 0; i < n; i++)
  {
    uint8_t c = p[i];

    if (tcpLen >= sizeof(tcpBuf)) tcpFlush(true);   /* слишком длинная строка */

    tcpBuf[tcpLen++] = c;
    tcpLastMs = millis();

    if (c == '\n' || c == '\r') tcpFlush(false);
  }
}

/* Тюнер шлёт одиночный 'j' без перевода строки (pid_tuner.py: ser.write(b'j')),
   а прошивка разбирает команду только по '\n'. Поэтому незавершённую строку
   закрываем сами, если пауза больше 25 мс. */
static void tcpIdle()
{
  if (tcpLen > 0 && (millis() - tcpLastMs) > 25u) tcpFlush(true);
}

static void bridgeAccept()
{
  WiFiClient nc = bridge.accept();   /* core 3.x; в 2.x было available() */
  if (!nc) return;

  if (bridgeConnected()) bridgeCli.stop();   /* один клиент за раз */
  bridgeCli = nc;
  bridgeCli.setNoDelay(true);
  stageLen = 0;
}

static void bridgePump()
{
  if (!bridgeConnected()) return;

  int n = bridgeCli.available();
  if (n <= 0) return;

  uint8_t b[64];
  while (n > 0)
  {
    size_t want = (n > (int)sizeof(b)) ? sizeof(b) : (size_t)n;
    size_t got  = bridgeCli.read(b, want);
    if (got == 0) break;
    tcpFeed(b, got);
    n -= (int)got;
  }
}

/* ==========================================================================
 *  ЖИВОСТЬ КАНАЛА
 *
 *  Прошивка ставит TRIP_COMM, если rpm_virt_sw && on && нет команд 5 с.
 *  Пингуем PG, только пока панель реально опрашивается или подключён TCP-мост:
 *  закрыли браузер — и защита снова работает как задумано.
 * ========================================================================== */

static void keepAlive()
{
  bool active = bridgeConnected() ||
                (lastPollMs != 0 && (millis() - lastPollMs) < POLL_ALIVE_MS);

  if (!active) return;

  if (millis() - lastPingMs >= PING_PERIOD_MS)
  {
    lastPingMs = millis();
    linkSend(String("PG"));
  }
}

/* ==========================================================================
 *  HTTP
 * ========================================================================== */

static const char PAGE_CAL[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="ru"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Автонастройка</title>
<style>
:root{--bg:#10151c;--fg:#e8eef6;--dim:#7d8aa0;--ok:#22c55e;--bad:#ef4444;--pri:#2563eb}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);font:20px/1.3 system-ui,Segoe UI,Roboto,sans-serif;padding:12px}
h1{font-size:22px;margin:4px 0 12px;color:var(--dim);letter-spacing:2px}
.big{font-size:72px;font-weight:700;line-height:1}
.big .t{color:var(--dim);font-size:44px}
.sub{font-size:24px;color:var(--dim);margin:6px 0 14px}
.row{display:flex;flex-wrap:wrap;gap:8px;margin:8px 0}
button{flex:1 1 auto;min-width:96px;padding:14px 10px;font-size:20px;border-radius:12px;border:1px solid #2a3444;background:#1a2230;color:var(--fg);font-weight:600}
button.green{background:var(--ok);color:#06210f;border-color:var(--ok)}
button.red{background:var(--bad);color:#2a0505;border-color:var(--bad)}
button.pri{background:var(--pri);color:#fff;border-color:var(--pri)}
#msg{font-size:22px;min-height:26px;color:var(--dim)}
pre{white-space:pre-wrap;word-break:break-all;font-size:13px;color:var(--dim);background:#0b0f15;padding:8px;border-radius:8px;max-height:160px;overflow:auto}
input,select{flex:1 1 100%;padding:12px 10px;font-size:17px;border-radius:12px;border:1px solid #2a3444;background:#0b0f15;color:var(--fg)}
</style></head><body>
<h1>АВТОНАСТРОЙКА</h1>
<div class="big"><span id="cur">—</span> <span class="t">/</span> <span id="tgt">—</span> <span class="t">А</span></div>
<div class="sub"><span id="st">ВЫКЛ</span> · точка <span id="pt">—</span> · цель <span id="tgtma">—</span> мА · <span id="why"></span> <span id="pass"></span> <span id="sok"></span> · trip <span id="trip">0</span></div>
<div class="sub">напряжение <b id="umv">—</b> В · uraw <span id="uraw">—</span> · датчик <span id="uok2">—</span> · доверие <span id="uval">—</span> · T <span id="th">—</span> °C · до 150 °C <span id="thp">—</span> %</div>
<div class="row">
<button data-c="UL1">РАЗБЛОК</button><button data-c="ON" class="pri">ПУСК</button><button data-c="OF" class="red">СТОП</button>
</div>
<div class="row"><button data-c="TQ0">ТЯГА ВЫКЛ</button><button data-c="SP0">ЭНКОДЕР</button><button data-c="RS">СБРОС RS</button></div>
<div class="row"><button id="uz" class="pri">UZ НОЛЬ</button><button id="us">US ШКАЛА</button></div>
<div class="sub" style="margin-top:14px">МОДЕЛЬ SP1 — токи, kФ, R (мОм)</div>
<div class="row"><button id="mget">MD СКАЧАТЬ</button><button id="mset" class="green">ML ЗАПИСАТЬ</button><button id="mclr" class="red">MX СТЕРЕТЬ</button></div>
<div class="row"><input id="min" placeholder="600,9385,900,14278,1200,19630,1500,23764,1800,28431,6000"></div>
<div class="row"><select id="msel"></select><button id="msave">СОХРАНИТЬ</button><button id="mdel">УДАЛИТЬ</button></div>
<div id="mm" class="sub"></div>
<div class="sub">задано <span id="set">0</span> об/мин · факт <span id="rpm">0</span></div>
<div class="row">
<button data-rv="800">800</button><button data-rv="1000">1000</button><button data-rv="1500">1500</button><button data-rv="2000">2000</button><button data-rv="3000">3000</button><button data-rv="6000">6000</button>
</div>
<div class="row"><button id="at" class="green">СТАРТ AT</button><button id="ax" class="red">СТОП AX</button></div>
<div class="row"><button id="ar">ОТЧЁТ AR</button><button id="as" class="pri">СОХРАНИТЬ AS</button></div>
<div id="msg"></div>
<div class="row"><button id="log">ЗАПИСЬ CSV</button><button id="dl">СКАЧАТЬ</button></div>
<pre id="rep">—</pre>
<script>
var IC=834, st=null, rows=[], logOn=false;
function $(id){return document.getElementById(id)}
function fmt(v,d){return (v===undefined||v===null||isNaN(v))?'—':Number(v).toFixed(d)}
var ST={0:'ВЫКЛ',1:'ПРОВЕРКА',2:'ЖДУ ТОК',3:'СБОР',4:'РАСЧЁТ',5:'КОНТРОЛЬ',6:'ГОТОВО',7:'ОШИБКА'};
var WHY={1:'авария',2:'режим',3:'таймаут',4:'расчёт',5:'контроль',6:'старт',7:'не режим 0',8:'смена защит',9:'защиты выкл',10:'смена CL/UV'};
async function cmd(c){try{var r=await fetch('/api/cmd?c='+encodeURIComponent(c),{cache:'no-store'});return r.ok;}catch(e){return false;}}
var bs=document.querySelectorAll('button[data-c]');
for(var i=0;i<bs.length;i++){bs[i].onclick=function(){cmd(this.getAttribute('data-c'))}}
var br=document.querySelectorAll('button[data-rv]');
for(var k=0;k<br.length;k++){br[k].onclick=function(){cmd('RV'+this.getAttribute('data-rv'))}}
$('at').onclick=async function(){ $('msg').textContent='AT…'; var ok=await cmd('AT'); $('msg').textContent=ok?'AT отправлен':'AT: нет связи'; };
$('ax').onclick=async function(){ await cmd('AX'); $('msg').textContent='AX отправлен'; };
$('ar').onclick=async function(){ $('msg').textContent='AR…'; if(!(await cmd('AR'))){$('msg').textContent='AR: нет связи';return;} var t0=Date.now(); while(Date.now()-t0<3000){ await new Promise(function(r){setTimeout(r,150)}); try{ var rc=await fetch('/api/cal',{cache:'no-store'}); var ag=Number(rc.headers.get('X-Cal-Age')); var tx=await rc.text(); if(rc.ok && tx!=='{}' && tx.length>2 && Number.isFinite(ag) && ag<=3000){ $('rep').textContent=tx; $('msg').textContent='отчёт получен'; return; } }catch(e){} } $('msg').textContent='нет свежего отчёта'; };
$('as').onclick=async function(){ if(st && st.on){ $('msg').textContent='AS: сначала остановите мотор'; return; } await cmd('AS'); $('msg').textContent='AS отправлен, ждём…'; setTimeout(function(){ $('msg').textContent=(st&&st.sok)?'AS: сохранено во FLASH':'AS: не сохранилось'; },1500); };
$('uz').onclick=async function(){ var ok=await cmd('UZ'); $('msg').textContent=ok?'UZ отправлен — проверьте, что на входе 0 В':'UZ: нет связи'; };
$('us').onclick=async function(){ var v=prompt('Фактическое напряжение на входе по мультиметру, мВ','60300'); if(!v) return; var d=String(v).replace(/\D/g,''); if(!d){ $('msg').textContent='US: нужно число в мВ'; return; } var ok=await cmd('US'+d); $('msg').textContent=ok?('US'+d+' отправлен — сверьте umv'):'US: нет связи'; };
/* --- модель: MD скачать / ML записать / MX стереть; имена — в localStorage --- */
function mkey(){return 'sp1_models_v1'}
function mload(){try{return JSON.parse(localStorage.getItem(mkey())||'{}')||{}}catch(e){return {}}}
function msave(o){localStorage.setItem(mkey(),JSON.stringify(o));mselFill()}
function mselFill(){var o=mload(),s=$('msel'),cur=s.value;s.innerHTML='';var ks=Object.keys(o);for(var i=0;i<ks.length;i++){var op=document.createElement('option');op.value=ks[i];op.textContent=ks[i];s.appendChild(op);}if(cur&&o[cur]!==undefined)s.value=cur;if(ks.length&&!s.value)s.value=ks[0];}
function mdl(){return String($('min').value||'').replace(/\s+/g,'')}
function fresh(){var t0=Date.now();return new Promise(function(res){var iv=setInterval(async function(){try{var rc=await fetch('/api/cal',{cache:'no-store'});var ag=Number(rc.headers.get('X-Cal-Age'));var tx=await rc.text();if(rc.ok&&tx!=='{}'&&tx.length>2&&Number.isFinite(ag)&&ag<=3000){clearInterval(iv);var j=null;try{j=JSON.parse(tx)}catch(e){}res(j&&j.cal?j.cal:null);return;}}catch(e){} if(Date.now()-t0>3000){clearInterval(iv);res(null);}},150);});}
$('mget').onclick=async function(){ $('mm').textContent='MD…'; if(!(await cmd('MD'))){$('mm').textContent='MD: нет связи';return;} var c=await fresh(); if(!c||c.mdl===undefined){$('mm').textContent='нет отчёта с моделью';return;} $('min').value=c.mdl; $('mm').textContent='модель получена: '+c.mdl; };
$('mset').onclick=async function(){ if(st && st.on){ $('mm').textContent='ML: сначала остановите мотор'; return; } if(!confirm('Записать модель в STM и во Flash?'))return; var m=mdl(); if(!/^\d+(,\d+){10}$/.test(m)){$('mm').textContent='нужно 11 чисел через запятую: 5×(ток,kФ) и R';return;} if(!(await cmd('ML'+m))){$('mm').textContent='ML: нет связи';return;} await new Promise(function(r){setTimeout(r,350)}); $('mm').textContent='ML отправлен, проверяю…'; if(!(await cmd('MD'))){$('mm').textContent='ML отправлен (MD не ответил)';return;} var c=await fresh(); if(!c||c.mdl===undefined){$('mm').textContent='ML отправлен, отчёт не пришёл';return;} $('min').value=c.mdl; $('mm').textContent=((c.mdl===m)?'модель записана и сохранена':'модель в FLASH другая: '+c.mdl)+(c.mr?' · отказов '+c.mr:''); };
$('mclr').onclick=async function(){ if(st && st.on){ $('mm').textContent='MX: сначала остановите мотор'; return; } if(!confirm('Стереть модель и вернуть заводскую таблицу 370 Вт?'))return; if(!(await cmd('MX'))){$('mm').textContent='MX: нет связи';return;} await new Promise(function(r){setTimeout(r,350)}); $('mm').textContent='стёрто; заводская модель в RAM'; await cmd('MD'); var c=await fresh(); if(c&&c.mdl!==undefined){$('min').value=c.mdl; $('mm').textContent='заводская: '+c.mdl+(c.mr?' · отказов '+c.mr:'');} };
$('msel').onchange=function(){var o=mload();if(o[this.value]!==undefined)$('min').value=o[this.value];};
$('msave').onclick=function(){ var m=mdl(); if(!/^\d+(,\d+){10}$/.test(m)){$('mm').textContent='сохранять нечего: формат неверен';return;} var n=prompt('Имя модели','370 Вт'); if(!n)return; var o=mload(); o[n]=m; msave(o); $('msel').value=n; $('mm').textContent='сохранено в браузере: '+n; };
$('mdel').onclick=function(){ var n=$('msel').value; if(!n)return; if(!confirm('Удалить модель «'+n+'» из браузера?'))return; var o=mload(); delete o[n]; msave(o); $('mm').textContent='удалено: '+n; };
mselFill();
$('log').onclick=function(){ logOn=!logOn; this.textContent=logOn?'СТОП ЗАПИСИ':'ЗАПИСЬ CSV'; $('msg').textContent=logOn?'запись начата':'запись остановлена'; };
$('dl').onclick=function(){ var head='t,rpm,cur_a,target_a,cal,pt,pass,why,sok,trip,umv_mv,uraw,uok2,uval\n'; var blob=new Blob([head+rows.join('\n')+'\n'],{type:'text/csv;charset=utf-8'}); var a=document.createElement('a'); a.href=URL.createObjectURL(blob); a.download='cal-'+new Date().toISOString().slice(0,19).replace(/[:T]/g,'-')+'.csv'; a.click(); };
async function tick(){ try{ var r=await fetch('/api/data',{cache:'no-store'}); var j=await r.json(); if(j && j.rpm!==undefined){ st=j; var I=(j.cur||0)/IC, T=(j.cali||0)/1000; $('cur').textContent=fmt(I,2); $('tgt').textContent=fmt(T,2); $('tgtma').textContent=(j.cali!==undefined?j.cali:'—'); $('set').textContent=fmt(j.rpm_set,0); $('rpm').textContent=fmt(j.rpm,0); $('st').textContent=ST[j.cal]||j.cal; $('pt').textContent=(j.calpt!==undefined?j.calpt:'—'); $('why').textContent=j.calwhy?('why: '+(WHY[j.calwhy]||j.calwhy)):''; $('pass').textContent=j.calpass?'PASS':''; $('sok').textContent=j.sok?'FLASH OK':''; $('trip').textContent=j.trip||0; $('umv').textContent=(j.umv===undefined?'—':(j.umv/1000).toFixed(2)); $('uraw').textContent=(j.uraw===undefined?'—':j.uraw); $('uok2').textContent=(j.uok2===undefined?'—':(j.uok2?'ОК':'НЕТ')); $('uval').textContent=(j.uval===undefined?'—':(j.uval?'ДА':'НЕТ')); $('th').textContent=(j.th===undefined?'—':(j.th/10).toFixed(1)); $('thp').textContent=(j.thp===undefined?'—':(j.thp/10).toFixed(0)); if(logOn && rows.length<20000){ rows.push([(Date.now()/1000).toFixed(2), j.rpm, I.toFixed(3), T.toFixed(3), j.cal, j.calpt, j.calpass, j.calwhy, j.sok, j.trip, j.umv, j.uraw, j.uok2, j.uval].join(',')); } } }catch(e){} setTimeout(tick,200); }
tick();
</script>
</body></html>)HTML";

static void handleRoot()
{
  web.sendHeader("Cache-Control", "no-store, must-revalidate");
  web.send_P(200, "text/html", PAGE_MAIN);
}

/* Полная панель со всеми настройками — по ссылке с главной */
static void handleFull()
{
  web.sendHeader("Cache-Control", "no-store, must-revalidate");
  web.send_P(200, "text/html", PAGE);
}

static void handleCalPage()
{
  web.sendHeader("Cache-Control", "no-store, must-revalidate");
  web.send_P(200, "text/html", PAGE_CAL);
}

static void handleData()
{
  httpReq++;
  lastPollMs = millis();

  web.sendHeader("Cache-Control", "no-store");
  web.sendHeader("Access-Control-Allow-Origin", "*");
  /* Без Expose-Headers браузер скрывает X-Stm/X-Frame-Age при запросе
     с другого origin (локальный HTML-клиент) — панель считала, что
     STM32 молчит. */
  web.sendHeader("Access-Control-Expose-Headers", "X-Stm, X-Frame-Age");

  if (lastLen == 0)
  {
    web.sendHeader("X-Stm", "none");
    web.sendHeader("X-Frame-Age", "0");
    web.send(200, "application/json", "{}");
    return;
  }

  uint32_t ageMs = millis() - lastFrameMs;

  web.sendHeader("X-Stm", frameFresh() ? "ok" : "stale");
  web.sendHeader("X-Frame-Age", String(ageMs));
  /* Отдаём кадр без копии в String: send(..., lastFrame) неявно создавал
     String на 1.2 КБ каждые 200–300 мс и фрагментировал кучу. */
  web.setContentLength(lastLen);
  web.send(200, "application/json", "");
  web.sendContent(lastFrame);
}

static void handleZones()
{
  web.sendHeader("Cache-Control", "no-store");
  web.sendHeader("Access-Control-Allow-Origin", "*");
  if (zoneLen == 0) { web.send(200, "application/json", "{}"); return; }
  web.send(200, "application/json", zoneFrame);
}

/* Журнал аварий: STM32 отдаёт его на EL, ESP запоминает кадр и отдаёт
   браузеру по /api/tlog — ровно как таблицу зон. */
static void handleCal()
{
  web.sendHeader("Cache-Control", "no-store");
  web.sendHeader("Access-Control-Allow-Origin", "*");
  web.sendHeader("Access-Control-Expose-Headers", "X-Cal-Age");
  web.sendHeader("X-Cal-Age", String(millis() - calMs));
  if (calLen == 0) { web.send(200, "application/json", "{}"); return; }
  web.send(200, "application/json", calFrame);
}

static void handleTlog()
{
  web.sendHeader("Cache-Control", "no-store");
  web.sendHeader("Access-Control-Allow-Origin", "*");
  if (tlogLen == 0) { web.send(200, "application/json", "{}"); return; }
  web.send(200, "application/json", tlogFrame);
}

static void handleCmd()
{
  lastPollMs = millis();

  if (!web.hasArg("c"))
  {
    web.send(400, "text/plain", "no c");
    return;
  }

  String c = web.arg("c");
  c.trim();

  if (!cmdAllowed(c))
  {
    web.send(400, "text/plain", "bad cmd");
    return;
  }

  if (c == "AR" || c == "MD" || c == "MX") { calLen = 0; calMs = 0; }   /* ждём новый отчёт, старый не показываем */
  linkSend(c);

  snprintf(cmdLog[cmdLogPos], sizeof(cmdLog[0]), "%s", c.c_str());
  cmdLogMs[cmdLogPos] = millis();
  cmdLogPos = (uint8_t)((cmdLogPos + 1) % 6);

  web.sendHeader("Cache-Control", "no-store");
  web.sendHeader("Access-Control-Allow-Origin", "*");
  web.send(200, "text/plain", "ok");
}

static String currentIp()
{
  if (staMode && WiFi.status() == WL_CONNECTED) return WiFi.localIP().toString();
  return WiFi.softAPIP().toString();
}

static void handleInfo()
{
  String j = "{";
  j += "\"fw\":\"" FW_VERSION "\",";
  j += "\"mode\":\"";
  j += staMode ? "AP+STA" : "AP";
  j += "\",";
  j += "\"ip\":\"";
  j += currentIp();
  j += "\",";
  /* Оба адреса сразу: по точке доступа и по домашней сети. Иначе в AP+STA
     непонятно, какой вводить с телефона. */
  j += "\"apip\":\"";
  j += WiFi.softAPIP().toString();
  j += "\",\"staip\":\"";
  if (staMode && WiFi.status() == WL_CONNECTED) j += WiFi.localIP().toString();
  j += "\",";
  j += "\"sta\":";
  j += (WiFi.status() == WL_CONNECTED) ? 1 : 0;
  j += ",\"rssi\":";
  j += (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0;
  j += ",\"clients\":";
  j += WiFi.softAPgetStationNum();
  j += ",\"frames\":";
  j += framesOk;
  j += ",\"bad\":";
  j += framesBad;
  j += ",\"bridge\":";
  j += bridgeConnected() ? 1 : 0;
  j += ",\"drops\":";
  j += bridgeDrops;
  j += ",\"btx\":";
  j += bridgeBytes;
  j += ",\"cmd\":";
  j += cmdsSent;
  j += ",\"fps\":";
  j += fpsVal;
  j += ",\"gap\":";
  j += frameGapMax;
  frameGapNow = (lastFrameMs != 0u) ? (millis() - lastFrameMs) : 0u;
  j += ",\"gapNow\":";
  j += frameGapNow;
  j += ",\"brx\":";
  j += bytesRx;
  j += ",\"hreq\":";
  j += httpReq;
  j += ",\"rst\":\"";
  j += ESP.getResetReason();
  j += "\",";
  j += "\"up\":";
  j += millis() / 1000u;
  j += ",\"cl\":\"";
  for (int i = 0; i < 6; i++)
  {
    uint8_t k = (uint8_t)((cmdLogPos + i) % 6);
    if (!cmdLog[k][0]) continue;
    j += cmdLog[k];
    j += "@";
    j += String(cmdLogMs[k] / 1000u);
    j += "s;";
  }
  j += "\"";
  j += "}";

  web.sendHeader("Cache-Control", "no-store");
  web.sendHeader("Access-Control-Allow-Origin", "*");
  web.send(200, "application/json", j);
}

static void handleFavicon()
{
  web.send(204, "text/plain", "");
}

/* ==========================================================================
 *  СЛУЖЕБНОЕ
 * ========================================================================== */

static void statsTick()
{
  uint32_t now = millis();
  if (now - fpsMark >= 1000u)
  {
    fpsVal   = fpsCount;
    fpsCount = 0;
    fpsMark  = now;
  }
}

/* ==========================================================================
 *  SETUP / LOOP
 * ========================================================================== */

void setup()
{
  /* Буфер приёма задаётся ДО begin: по умолчанию 256 байт, на 460800 это 5 мс. */
  Serial.setRxBufferSize(RX_BUFFER_SIZE);
  Serial.begin(LINK_BAUD);
  /* readBytes() по умолчанию ждёт до 1000 мс, если запрошено больше байт,
     чем пришло. При гонке с прерыванием UART это подвешивает loop() на
     секунду. 5 мс достаточно: кадр идёт 52 мс, байты приходят пачками. */
  Serial.setTimeout(5);
  Serial.swap();                 /* UART0 -> GPIO13 (RX) / GPIO15 (TX) */
  Serial.setDebugOutput(false);  /* чтобы отладочный вывод не ушёл в STM32 */

  WiFi.persistent(false);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setAutoReconnect(true);

  staMode = (STA_SSID[0] != '\0');

  if (staMode)
  {
    /* Панель доступна сразу в точке доступа, подключение к роутеру идёт фоном:
       блокирующий while(WiFi.status()!=WL_CONNECTED) здесь недопустим — на
       460800 UART переполнится за время ожидания. */
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(AP_SSID, AP_PASS, AP_CH, false, 4);
    if (STA_IP[0] != '0')
    {
      IPAddress ip, gw, mask;
      ip.fromString(STA_IP);
      gw.fromString(STA_GW);
      mask.fromString(STA_MASK);
      WiFi.config(ip, gw, mask);
    }
    WiFi.begin(STA_SSID, STA_PASS);
  }
  else
  {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS, AP_CH, false, 4);
  }

  web.on("/", handleRoot);
  web.on("/full", handleFull);
  web.on("/cal", handleCalPage);
  web.on("/api/data", handleData);
  web.on("/api/cmd", handleCmd);
  web.on("/api/info", handleInfo);
  web.on("/api/zones", handleZones);
  web.on("/api/tlog", handleTlog);
  web.on("/api/cal", handleCal);
  web.on("/favicon.ico", handleFavicon);
  web.begin();

  bridge.begin();
  bridge.setNoDelay(true);

  mdnsReady = MDNS.begin("motor");
  if (mdnsReady) MDNS.addService("http", "tcp", HTTP_PORT);

  fpsMark = millis();
}

/* --- Сторож домашней сети ------------------------------------------------
   Модуль подключается к роутеру в фоне, но штатный автореконнект ESP8266
   после нескольких неудач сдаётся и молча остаётся в одной точке доступа.
   Снаружи это выглядит как «к сети не подключается, а через точку работает».
   Раз в 10 секунд пробуем заново и после восстановления поднимаем mDNS. */
static void wifiTick()
{
  static uint32_t lastTry = 0;
  static uint8_t  wasUp = 0;
  uint32_t now = millis();

  if (!staMode) return;

  if (WiFi.status() == WL_CONNECTED)
  {
    if (!wasUp)
    {
      wasUp = 1;
      mdnsReady = MDNS.begin("motor");
      if (mdnsReady) MDNS.addService("http", "tcp", HTTP_PORT);
    }
    lastTry = now;
    return;
  }

  wasUp = 0;
  if ((now - lastTry) > 10000u)
  {
    lastTry = now;
    WiFi.begin(STA_SSID, STA_PASS);
  }
}

void loop()
{
  uartPump();        /* UART первым: на 460800 каждая миллисекунда дорога */

  web.handleClient();

  uartPump();
  bridgeAccept();
  bridgePump();
  tcpIdle();

  keepAlive();
  statsTick();
  wifiTick();

  if (mdnsReady) MDNS.update();
}



