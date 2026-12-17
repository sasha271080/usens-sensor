/**
  ******************************************************************************
  * @file    mc.c
  * @brief   Ядро контроллера ДПТ — каскадная структура управления.
  *
  *        ┌──────────┐  rpm_ref  ┌──────────────┐  i_ref  ┌────────────┐ duty
  *  PA2 → │  рампа   │──────────▶│ контур       │────────▶│ контур     │────▶ ШИМ
  *        │ уставки  │           │ СКОРОСТИ ПИД │  клип   │ ТОКА  ПИ   │
  *        └──────────┘           └──────────────┘    ▲    └────────────┘
  *                                      ▲            │           ▲
  *                                 rpm_meas      PA3 / защиты   i_meas
  *                                 (энкодер)                   (PA0-PA1)
  *
  *  Смысл переделки: внешний контур больше НЕ управляет ШИМ напрямую. Он
  *  просит ТОК. Ток — это момент, поэтому «ограничение момента»,
  *  «пусковой ток» и «тяговый режим» становятся одним и тем же действием —
  *  клипом уставки тока. Пусковой ток ограничен по построению, а не
  *  таймерами и min-селекторами.
  ******************************************************************************
  */

#include "main.h"
#include "mc.h"
#include "mc_wifi.h"
#include "usbd_cdc_if.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdint.h>

/* Версия MCU для телеметрии: отличает сборки при разборе логов. */
#define MCU_FW "30c84c5-usens49"

extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim1;

/* ==========================================================================
 *  БУФЕР АЦП
 *
 *  ИСПРАВЛЕНА ГОНКА. Раньше DMA работал в CIRCULAR и непрерывно писал в
 *  буфер, а process_frame() читал этот же буфер целиком — первые отсчёты
 *  кадра затирались прямо во время расчёта. Теперь обрабатывается та
 *  половина, в которую DMA в данный момент НЕ пишет.
 * ========================================================================== */
volatile uint16_t mc_adc_buf[ADC_BUF_LEN];

static volatile uint8_t  half_ready = 0;
static volatile uint8_t  full_ready = 0;
static volatile uint16_t adc_seq = 0;       /* сколько полубуферов выдал DMA */
static uint16_t          adc_seq_seen = 0;  /* сколько обработал главный цикл */
static volatile uint32_t adc_overrun = 0;   /* не успели обработать */

/* ==========================================================================
 *  ВРЕМЯ: TIM2 расширен до 32 бит
 *
 *  Раньше период энкодера считался по 16-битному TIM2->CNT: на оборотах
 *  ниже ~15 об/мин счётчик переполнялся и rpm вычислялся из мусора.
 * ========================================================================== */
static volatile uint32_t tim2_high = 0;

void mc_tim2_overflow(void)
{
  tim2_high++;
}

uint32_t mc_us(void)
{
  uint32_t h, cnt;
  uint32_t pm = __get_PRIMASK();
  __disable_irq();

  cnt = TIM2->CNT;
  h   = tim2_high;

  /* ВАЖНО: проверка UIF, а не сравнение tim2_high до/после.
     Мы можем быть внутри EXTI энкодера (приоритет 0), который перебивает
     TIM2 (приоритет 1) — обработчик переполнения ЗАПУСТИТЬСЯ НЕ МОЖЕТ,
     и tim2_high гарантированно отстаёт. Сравнение h1!=h2 этот случай не
     видит (оба чтения дают одно старое значение), время прыгает назад на
     65536 мкс, в mc_enc_edge беззнаковое вычитание даёт период ~4.29e9,
     кольцо забивается мусором и rpm залипает на нуле -> ложный TRIP_ENC. */
  if (TIM2->SR & TIM_SR_UIF)
  {
    cnt = TIM2->CNT;   /* мог обнулиться между строками — перечитываем */
    h++;
  }

  if (!pm) __enable_irq();
  return (h << 16) | cnt;
}

/* ==========================================================================
 *  ЭНКОДЕР: M/T-метод
 *
 *  Было: rpm = 1e6 / период_одного_импульса, пересчёт только по фронту.
 *  Две беды — шум квантования на малых оборотах и, главное, ЗАМИРАНИЕ
 *  показаний при остановке вала (фронтов нет -> rpm_meas навсегда держит
 *  последнее значение, регулятор считает, что мотор крутится).
 *
 *  Стало:
 *    - в прерывании только накопление: счётчик импульсов и суммарное время;
 *    - расчёт в контуре скорости: rpm = 60e6 * N / (PPR * dt);
 *    - фронтов не было дольше ENC_TIMEOUT_US — обороты 0, честно;
 *    - между фронтами показание сползает вниз по физическому потолку.
 * ========================================================================== */
/* ==========================================================================
 *  ЭНКОДЕР: M/T-метод с кольцевым буфером на ПОЛНЫЙ ОБОРОТ
 *
 *  Проблема исходного кода: окно ~12 мс ловило случайный кусок периода
 *  биения диска (осевое качание в оптопаре). Биение повторяется раз за
 *  оборот — это синусоида, и её интеграл за период равен нулю.
 *  Усреднение ровно по ENC_PPR импульсам (полный оборот) убирает биение
 *  тождественно, без калибровки и без фазовой привязки.
 * ========================================================================== */
static volatile uint32_t enc_ring[ENC_PPR];   /* кольцо периодов */
static volatile uint32_t enc_ring_sum = 0;    /* сумма периодов в кольце */
static volatile uint8_t  enc_ring_cnt = 0;    /* сколько накоплено (до 60) */
static volatile uint8_t  enc_ring_idx = 0;    /* индекс записи */
static volatile uint8_t  enc_med_cnt = 0;     /* принято периодов после таймаута (до 3) */
static volatile uint8_t  enc_anom_cnt = 0;    /* подряд аномальных периодов */
static volatile uint32_t enc_last_us = 0;
static volatile uint8_t  enc_first   = 1;
static volatile uint32_t enc_glitch  = 0;
static volatile uint32_t enc_good    = 0;
static volatile uint32_t enc_good_total = 0;   /* не сбрасывается раз в секунду */

/* EW — целевое окно усреднения периода, мкс. Было жёстко 60000 с полом
   в 4 периода: на 60 об/мин это 67 мс задержки и просадка под нагрузкой,
   которую контур физически не успевает отработать. 6000 = 1..2 периода. */
volatile uint32_t enc_win_us = 6000;

/* --- измерение по ЦЕНТРАМ прорезей ------------------------------------
   У щелевого датчика плавает ШИРИНА импульса (порог компаратора, засветка,
   фреза, RC на входе), а не положение прорези. Всё это симметрично
   раздвигает/сжимает края, центр прорези при этом стоит — он задан
   делением окружности на ЧПУ. Меряем разность соседних центров:
   постоянный сдвиг в разности исчезает, остаётся честная геометрия.
   ENC_USE_CENTER в mc.h: 1 = метод центров, 0 = старый (по нарастающим). */
static volatile uint32_t enc_t_rise    = 0;   /* время нарастающего фронта */
static volatile uint8_t  enc_have_rise = 0;   /* фронт поймали, ждём спад  */
static volatile uint32_t enc_prev_ctr  = 0;   /* центр предыдущей прорези  */
static volatile uint8_t  enc_have_ctr  = 0;   /* есть с чем сравнивать     */
static volatile uint32_t enc_last_w    = 0;   /* ширина, для диагностики   */

/* Приём готового периода в кольцо. Логика НЕ ИЗМЕНЕНА — это дословно
   прежний блок из mc_enc_edge, только период приходит параметром,
   а не вычисляется внутри. */
static void enc_push_period(uint32_t d, uint32_t now)
{
  if (d > ENC_TIMEOUT_US)
  {
    enc_glitch++;
    enc_med_cnt = 0;                   /* после остановки медиана только по новым */
    enc_last_us = now;
    return;
  }

  if (d < ENC_MIN_PULSE_US)
  {
    enc_glitch++;                      /* дребезг: период не принимаем */
    return;
  }

  enc_good++;
  enc_good_total++;
  enc_last_us = now;

  /* Антизалипание нужно там, где период короткий и аномалия означает
     помеху. На низах (период > 3 мс) вдвое больший период — это
     нормальное торможение, а не глюк: фильтр только мешает трогаться. */
  if (enc_ring_cnt >= ENC_PPR && enc_ring_sum > 0u &&
      (enc_ring_sum / ENC_PPR) < 3000u)
  {
    uint32_t avg = enc_ring_sum / ENC_PPR;
    /* Порог 1.5, а не 2: потерянный фронт даёт период РОВНО вдвое больше,
       и условие "> avg*2" его пропускало. После этого обороты на один
       отсчёт падали вдвое, а контур влуплял скважность до 50 %.
       Проверено на стенде: срабатывания защиты на 1470 об/мин прекратились. */
    if (d > (avg * 3u) / 2u || d * 2u < avg)
    {
      uint8_t slowing = (d > avg * 2u);
      enc_anom_cnt++;

      if (enc_anom_cnt >= 8u)
      {
        enc_anom_cnt = 0;
        for (uint8_t i = 0; i < ENC_PPR; i++)
          enc_ring[i] = d;
        enc_ring_sum = (uint32_t)ENC_PPR * d;
        enc_ring_idx = 0;
      }
      else if (!slowing)
      {
        enc_glitch++;
      }
      return;
    }
    else enc_anom_cnt = 0;
  }

  /* кольцевой буфер периодов: полный оборот = ровно ENC_PPR шт */
  uint32_t old = enc_ring[enc_ring_idx];
  enc_ring[enc_ring_idx] = d;
  enc_ring_sum += d - old;
  if (enc_ring_cnt < ENC_PPR) enc_ring_cnt++;
  if (enc_med_cnt < 3u) enc_med_cnt++;
  enc_ring_idx = (enc_ring_idx + 1u) % ENC_PPR;
}

void mc_enc_edge(void)
{
  uint32_t now = mc_us();

#if ENC_USE_CENTER

  /* Уровень читаем сразу: EXTI на оба фронта не говорит, какой именно
     это был, а на 2500 об/мин полка длится ~200 мкс — успеваем. */
  uint8_t level = (GPIOB->IDR & GPIO_PIN_5) ? 1u : 0u;

  if (level)
  {
    /* Начало прорези. Период ещё не готов — только запоминаем момент.
       Если предыдущий спад потерян, затираем старое: пропустим одну
       прорезь, следующий период окажется двойным и его поймает фильтр
       аномалий. Само вылечится. */
    enc_t_rise    = now;
    enc_have_rise = 1u;
    return;
  }

  /* Конец прорези. */
  if (!enc_have_rise) return;          /* спад без начала — игнорируем */
  enc_have_rise = 0u;

  uint32_t w = now - enc_t_rise;       /* ширина импульса */
  if (w < ENC_MIN_WIDTH_US || w > ENC_TIMEOUT_US)
  {
    enc_glitch++;
    return;
  }
  enc_last_w = w;

  /* СЕРЕДИНА прорези: w уже разность, прибавление к enc_t_rise корректно
     в беззнаковой арифметике даже через границу 32 бит. */
  uint32_t ctr = enc_t_rise + (w >> 1);

  if (!enc_have_ctr)
  {
    enc_prev_ctr = ctr;
    enc_have_ctr = 1u;
    enc_last_us  = now;
    enc_first    = 0u;
    return;
  }

  uint32_t d = ctr - enc_prev_ctr;
  enc_prev_ctr = ctr;   /* двигаем ВСЕГДА, даже если период отбракуют */
  enc_push_period(d, now);

#else   /* старый способ: по нарастающим фронтам */

  if (enc_first) { enc_first = 0u; enc_last_us = now; return; }
  enc_push_period(now - enc_last_us, now);

#endif
}

/* Скользящая статистика качества датчиков.
   Было: счётчики только росли и никогда не сбрасывались, поэтому один
   плохой контакт при включении держал аварийную индикацию до перезагрузки. */
static uint32_t enc_glitch_win = 0, enc_good_win = 0, enc_stat_us = 0;
static uint32_t pot_glitch_win = 0;

static int32_t enc_read_rpm(void)
{
  uint32_t cnt;
  __disable_irq();
  cnt = enc_ring_cnt;
  __enable_irq();

  uint32_t since = mc_us() - enc_last_us;

  if (since > ENC_TIMEOUT_US)
    return 0;                          /* вал стоит — без вариантов */
  if (cnt == 0u)
    return 0;                          /* ещё нет ни одного принятого периода */

  int32_t rpm = 0;
  {
    /* Окно усреднения задаётся EW (см. enc_win_us).
       На высоких оборотах в окно влезает весь оборот — биение диска
       гасится ровно как раньше. На низких берём один-два периода:
       при 100 об/мин полный оборот это 600 мс запаздывания. */
    __disable_irq();
    uint8_t  idx  = enc_ring_idx;
    uint32_t last = enc_ring[(idx + ENC_PPR - 1u) % ENC_PPR];
    uint8_t  mcnt = enc_med_cnt;
    uint32_t med3 = 0u;
    if (mcnt >= 3u)
    {
      uint32_t a = last;
      uint32_t b = enc_ring[(idx + ENC_PPR - 2u) % ENC_PPR];
      uint32_t c = enc_ring[(idx + ENC_PPR - 3u) % ENC_PPR];
      uint32_t t;
      if (a > b) { t = a; a = b; b = t; }
      if (b > c) { t = b; b = c; c = t; }
      if (a > b) { t = a; a = b; b = t; }
      med3 = b;
    }
    __enable_irq();

    /* На низах (период >= 3 мс, ниже ~333 об/мин) кольцевой антиглитч
       отключён. Берём медиану трёх последних принятых периодов: одиночный
       сдвоенный/укороченный период отбрасывается, реальное изменение
       скорости подтверждается двумя периодами. Задержка ~один период
       (4.3 мс на 232 об/мин); выше 333 об/мин путь не меняется. */
    uint8_t use_med3 = (mcnt >= 3u && med3 >= 3000u) ? 1u : 0u;
    if (use_med3) last = med3;

    uint32_t win = (enc_win_us > 0u) ? enc_win_us : 60000u;
    uint32_t n = (last > 0u) ? (win / last) : (uint32_t)ENC_PPR;
    if (n < 1u)                n = 1u;
    if (n > (uint32_t)ENC_PPR) n = ENC_PPR;
    if (n > (uint32_t)cnt)     n = cnt;

    /* Сумму считаем БЕЗ запрета прерываний.
       Раньше здесь стоял цикл под __disable_irq(): до 60 итераций с делением
       по модулю внутри — это десятки микросекунд, и всё это время фронт
       энкодера ждал. На 4000 об/мин фронт приходит каждые 120 мкс, так что
       ожидание регулярно попадало на фронт, и метка времени ставилась позже.
       На стенде доля выбросов периода падала с 9 % до 2,8 %.
       Каждый элемент кольца — выровненное 32-битное слово, читается атомарно:
       если прерывание обновит слот во время чтения, получим либо старое,
       либо новое значение, но в обоих случаях настоящий период. */
    uint32_t s = 0;
    if (use_med3)
    {
      n = 1u;
      s = med3;
    }
    else
    {
      uint8_t  j = idx;
      for (uint32_t i = 0; i < n; i++)
      {
        if (j == 0u) j = ENC_PPR;      /* шаг назад по кольцу без деления */
        j--;
        s += enc_ring[j];
      }
    }

    if (s > 0)
      rpm = (int32_t)((60000000ULL * n) / ((uint64_t)ENC_PPR * s));
  }

  /* Физический потолок: показание не может превышать предел, задаваемый
     временем с последнего фронта — отсекает выброс от сдвоенных импульсов */
  if (since > 0 && rpm > 0)
  {
    int32_t cap = (int32_t)(60000000ULL / ((uint64_t)ENC_PPR * since));
    if (rpm > cap) rpm = cap;
  }
  if (rpm > RPM_MAX * 2) rpm = RPM_MAX * 2;
  return rpm;
}

/* Размах периодов в кольце, в промилле от среднего (биение за оборот).
   0 = идеальный диск, 100 = разброс 10 %. Выводится в телеметрию. */
static uint32_t enc_spread_pct(void)
{
  uint32_t copy[ENC_PPR];
  __disable_irq();
  for (uint8_t i = 0; i < ENC_PPR; i++)
    copy[i] = enc_ring[i];
  __enable_irq();

  uint32_t mn = 0xFFFFFFFFu, mx = 0u, s = 0u, nz = 0u;
  for (uint8_t i = 0; i < ENC_PPR; i++)
  {
    uint32_t p = copy[i];
    if (p == 0u) continue;
    nz++;
    if (p < mn) mn = p;
    if (p > mx) mx = p;
    s += p;
  }
  if (nz < 2u || s == 0u) return 0u;
  uint32_t avg = s / nz;
  if (avg == 0u) return 0u;
  return (uint32_t)(((uint64_t)(mx - mn) * 1000u) / avg);
}

/* Геттеры для mc_disp.c: статические переменные не видны из другого файла. */
uint32_t mc_get_adc_overrun(void) { return adc_overrun; }
int32_t  mc_get_enc_spread_pct(void) { return (int32_t)enc_spread_pct(); }

/* Счётчики дребезга за последнюю секунду. Сырые enc_glitch/enc_good
   обнуляются каждую секунду, поэтому наружу отдаём именно _win-снимок:
   иначе поймаем случайную фазу. Читаются в телеметрии (eg, eok). */
uint32_t mc_get_enc_glitch(void) { return enc_glitch_win; }
uint32_t mc_get_enc_good(void)   { return enc_good_win; }

/* Скважность прорези в промилле: 500 = прорезь равна перемычке.
   Сильное отклонение от 500 — прямое доказательство, что ширина и период
   не совпадают, то есть метод центров работает не зря. */
uint32_t mc_get_enc_duty(void)
{
  uint32_t w = enc_last_w;
  uint32_t avg = (enc_ring_cnt >= ENC_PPR) ? (enc_ring_sum / ENC_PPR) : 0u;
  if (avg == 0u) return 0u;
  return (uint32_t)(((uint64_t)w * 1000u) / avg);
}

/* ==========================================================================
 *  ФИЛЬТРЫ
 *
 *  Всё в масштабе x256. Было: `x += (new - x) / 4` на целых, и при разнице
 *  меньше 4 приращение обнулялось — фильтр замирал ровно там, где нужна
 *  точность (малая ошибка). Тот же дефект был в интерполяции
 *  коэффициентов: `kp += (target - kp) / 8` никогда не доходил до цели.
 * ========================================================================== */
#define FX 8                           /* дробных бит */
#define TO_FX(x)   ((int32_t)(x) << FX)
#define FROM_FX(x) ((x) >> FX)

static inline int32_t lp_fx(int32_t state_fx, int32_t input, int32_t shift)
{
  return state_fx + ((TO_FX(input) - state_fx) >> shift);
}

static inline int32_t clamp(int32_t v, int32_t lo, int32_t hi)
{
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/* ==========================================================================
 *  СОСТОЯНИЕ
 * ========================================================================== */
volatile int32_t  mc_rpm_meas = 0;
/* Источник скорости для контура: 0 — энкодер, 1 — модель, 2 — авто
   (модель, если энкодер молчит при приличном токе). mc_rpm_est — оценка,
   обновляется в телеметрии 10 раз в секунду. */
volatile uint8_t  spd_src    = 0;
volatile uint8_t  spd_act    = 0;
static volatile uint8_t eq_override = 0u;   /* 1 — Q3 держит west по эталону */
/* Модельный режим (SP1/SP2): отдельные множители коэффициентов и заморозка
   адаптаций. По умолчанию — рабочая точка 03.12.2026: Kp 160 % (MK1600),
   Ki 100 % (MI1000), Kd 40 % (MD400), заводская таблица (MT0),
   est_scale/ripple заморожены, FF включена (MQ0); SL=2.
   Профиль можно менять командами и сохранять кнопкой «Сохранить в Flash»
   (отдельная запись после Cfg_t).
   Вернуть штатное поведение: MK1000 MI1000 MD1000 MF0 MR0 MQ1 MT1; SL16. */
volatile uint16_t mc_model_kp_pm = 1600u;
volatile uint16_t mc_model_ki_pm = 1000u;
volatile uint16_t mc_model_kd_pm = 400u;
volatile uint8_t  mc_model_freeze_scale = 1u;
volatile uint8_t  mc_model_ripple_off   = 1u;
volatile uint8_t  mc_model_ff_off       = 0u;
/* 0 — фабричная таблица kФ (для сравнения с рабочей прошивкой), 1 — калиброванная. */
volatile uint8_t  mc_model_tab_sel      = 0u;
/* 1 — профиль принят из Flash. Нужен телеметрии: видно, перекрыл ли
   сохранённый профиль запечённый (так 03.12.2026 пропала жёсткость). */
volatile uint8_t  mc_model_cfg_loaded   = 0u;
volatile int32_t  mc_rpm_est = 0;
static void est_reset(void);
/* Скорость по энкодеру отдельной цепочкой: защиты берут её, а не тот
   источник, по которому идёт управление. */
volatile int32_t  mc_rpm_enc = 0;
volatile int32_t  mc_rpm_set  = 0;
volatile int32_t  mc_i_meas   = 0;
/* --- Датчик напряжения AMC1311 (PB0=VOUTP, PB1=VOUTN) ------------------
   mc_u_raw — сырая разность выходов в отсчётах АЦП; mc_u_dv — напряжение
   на клеммах двигателя в дВ (0.1 В), именно оно идёт в модель.
   u_gain_uv — мкВ на отсчёт, u_off_cnt — смещение в отсчётах: обе величины
   получаются калибровкой (UZ/US) и хранятся в Cfg_t. */
volatile int32_t  mc_u_raw    = 0;
volatile int32_t  mc_u_dv     = 0;
volatile uint8_t  mc_u_ok     = 0u;   /* живость+диапазон: состояние датчика */
volatile uint8_t  mc_u_force_calc = 1u; /* 1 — модель всегда на расчётном U (UO1), 0 — датчик (UO0) */
static int32_t    u_raw_ffx   = 0;        /* фильтр разности в Q8, чтобы не было мёртвой зоны */
static int32_t    u_gain_uv   = 135000;   /* 0.135 В/отсчёт по номиналам делителя */
static int32_t    u_off_cnt   = 0;
/* Сглаживание датчика для модели: медиана пяти блоков отсекает одиночные
   выбросы ШИМ (межканальный сдвиг P/N, наводка), EMA снимает остаток.
   Входной RC уменьшен: 4.7 мкФ → 100 нФ, теперь tau = (17.8k + 1k)·100 нФ
   ≈ 1.9 мс вместо 88 мс, поэтому фильтр можно сделать быстрым: EMA tau
   ≈ 1.5 мс (было 40 мс). Фильтр кормит шкалу модели (u_meas_scaled_dv):
   сырое mc_u_dv остаётся для телеметрии umv и проверок. На отказе фильтр
   держит последнее достоверное значение. */
#define U_FLT_MED  5u
#define U_FLT_ALPHA 750u  /* Q12: tau ~= 1.5 мс при блоке 273 мкс */
static int32_t    u_med_buf[U_FLT_MED];
static uint8_t    u_med_pos  = 0u;
static int32_t    u_sens_flt_dv = 0;      /* дВ, сглаженное значение датчика */
static uint8_t    u_flt_init = 0u;

/* --- Быстрый след срыва --------------------------------------------------
   36 слотов по 8 блоков (~2.2 мс). Держим 8 отсчётов предыстории и 20 после
   триггера — в кадр уходят 28. Триггер — подтверждённый провал тока
   (нагрузку убрали) или сброс скважности при включённом мосте (P12).
   После триггера след ЗАМОРАЖИВАЕТСЯ: пока идёт выдача, кольцо не
   перезаписывается, иначе панель видит скользящее окно, а не событие. */
#define FAST_SLOTS 72u
#define FAST_PRE   12u
#define FAST_POST  60u
#define FAST_N     (FAST_PRE + FAST_POST)   /* 72 в кадре, двумя частями */
#define FAST_DIV   37u                      /* 37 блоков ≈ 10.1 мс, окно ~0.73 с */
static int16_t    fast_trace[FAST_SLOTS][5];
static uint16_t   fast_seq  = 0u;         /* номер следа для склейки частей */
static uint8_t    fast_pos  = 0u;
static uint8_t    fast_fill = 0u;         /* сколько отсчётов ещё пишем после триггера */
static uint8_t    fast_trig = 0u;         /* индекс триггерного отсчёта */
static uint8_t    fast_drop = 0u;         /* подтверждение провала тока */
static uint8_t    fast_zero = 0u;         /* подтверждение duty = 0 */
static uint8_t    fast_ready = 0u;        /* след зафиксирован, кольцо не пишем */
static uint8_t    fast_hold  = 0u;        /* сколько тиков ещё отдавать */
static uint8_t    fast_phase = 0u;        /* 0 — A, 1 — обычный, 2 — B, 3 — обычный */
static uint8_t    fast_cool  = 0u;        /* пауза между триггерами, тики телеметрии */
static uint8_t    fast_div   = 0u;
static int32_t    fast_prev_i = 0;
static int32_t    fast_prev_duty = 0;
volatile uint8_t  mc_fast_dump_req = 0u;  /* команда FT */
volatile uint8_t  mc_cfg_dump_req  = 0u;  /* команда CG: выдать текущие параметры модели */
volatile uint8_t  mc_coast_fast = 1u;     /* ED: 1 — быстрое забывание оценки на выбеге (0.7 с), 0 — 2 с */
static uint8_t    u_valid     = 0u;   /* датчик в доверии (диагностика и защиты) */
static uint8_t    u_trust_ok  = 0u;   /* диапазон+живость+согласие с моделью (для детектора стопа) */
static uint8_t    u_use_model = 0u;   /* модель берет U с датчика (UO0 + доверие + UK) */
static uint8_t    u_cal_zero  = 0u;       /* ноль откалиброван (UZ) */
static uint8_t    u_cal_gain  = 0u;       /* шкала откалибрована (US) */
/* Дренажный счётчик доверия датчику (leaky bucket). Одиночные сбои не рвут
   доверие, реальная потеря снимается за ~50 мс. Пороги в блоках (273 мкс):
   вход 64 блока ≈ 17 мс, выход 384 блока ≈ 105 мс, снятие при полной
   потере (−2/блок) ≈ 52 мс, мёртвый канал (−16/блок) ≈ 6.5 мс. */
static uint16_t   u_credit    = 0u;       /* 0..1024, «кредит» доверия датчику */
#define U_CR_FULL      1024u
#define U_CR_IN        512u        /* порог ВХОДА доверия */
#define U_CR_OUT       128u        /* порог ВЫХОДА (гистерезис) */
#define U_CR_UP          8u
#define U_CR_DOWN        2u
#define U_CR_KILL       16u
/* Минимальная скважность, с которой датчику напряжения можно верить.
   Было 5 % (50 промилле): на 300–900 об/мин скважность 2.6–4.8 %, и датчик
   отключался ровно там, где нужен для модели. 1 % оставляет защиту от
   плавающего входа на стоянке, но пускает датчик на малый ход. */
#define UV_DUTY_MIN     10u
#define UV_DUTY_PLAUS   15u      /* 1.5 %: с этой скважности окно правдоподобия осмысленно */
/* --- Тепловая модель обмотки -------------------------------------------
   Считается раз в 100 мс (в telemetry). Модель первого порядка:
   C·dT/dt = P_потерь − (T − T_среды)/R_тепл. Потери — I²R(T) плюс щётки.
   Это оценка для защиты и тренда, а не термометр: точность ±10–20 °C. */
volatile int32_t  mc_temp_x10 = TH_T_AMB_C * 10;
volatile int32_t  mc_r_mohm   = TH_R0_MOHM;
volatile int32_t  mc_p_loss   = 0;
static int32_t    th_pct     = 0;   /* доля до 150 °C, 0..1000 */
static int32_t    th_hot     = 0;   /* 1, если T > 130 °C */
static int32_t    th_eta     = 0;   /* оценка времени до 150 °C, с (0 = не греется) */
volatile uint32_t mc_thi_pm  = 0u;  /* таймер I²t-защиты, 0..1000 (1000 = порог) */
static uint32_t   th_last_us = 0;
static uint64_t   th_i2_acc  = 0;   /* накопленный mc_rms_sq по блокам */
static uint32_t   th_i2_n    = 0;   /* сколько блоков накоплено */

/* Сопротивление обмотки, Ом. Одно на весь проект: им пользуются оценщик
   скорости (est_rpm), автомат пуска и тепловая модель. Загружается из CAL2;
   до загрузки — 6 Ом (370 Вт). */
static float est_r_ohm = 6.0f;   /* R обмотки, Ом: из загруженной модели или 6.0 */

/* Единый эффективный R: тепловой, но не ниже модельного (холодного).
   Им пользуются и оценщик скорости, и проверка R3 — иначе на прогретом
   моторе они считают по разным R и «разъезжаются». */
static float r_eff_ohm(void)
{
  float r = (float)mc_r_mohm / 1000.0f;
  if (r < est_r_ohm) r = est_r_ohm;
  return r;
}

static void thermal_tick(void)
{
  uint32_t now = mc_us();
  float dt = (th_last_us != 0u) ? ((float)(now - th_last_us) / 1000000.0f) : 0.1f;
  th_last_us = now;
  if (dt < 0.01f) return;               /* слишком часто — не считаем */
  if (dt > 0.5f)  dt = 0.5f;            /* пауза (отладка) — не разгоняем модель */

  /* Потери I²R — по ДЕЙСТВУЮЩЕМУ току, усреднённому за интервал: квадрат
     тока копится по блокам (см. process_block), поэтому один «тихий»
     блок не занижает нагрев. Щётки — по среднему току. */
  float rms2 = (th_i2_n > 0u) ? ((float)th_i2_acc / (float)th_i2_n)
                              : 0.0f;   /* блоков не было — тока нет */
  th_i2_acc = 0u;
  th_i2_n   = 0u;
  float i_rms = sqrtf(rms2) / (float)I_CNT_PER_A;
  float i_avg = (float)mc_i_meas / (float)I_CNT_PER_A;
  float ai    = (i_avg < 0.0f) ? -i_avg : i_avg;
  float t_c   = (float)mc_temp_x10 / 10.0f;
  /* База R — из загруженной модели (CAL2), а не жёсткая TH_R0: иначе для
     250 Вт (R≈30 Ом) потери I²R занижались бы в 5 раз. TH_R0 остаётся
     запасным значением до загрузки модели. */
  float r0    = (est_r_ohm > 0.5f) ? est_r_ohm : ((float)TH_R0_MOHM / 1000.0f);
  float r     = r0 *
                (1.0f + ((float)TH_ALPHA_X1000 / 1000.0f) * (t_c - (float)TH_T_AMB_C));
  float p     = i_rms * i_rms * r + ai * ((float)TH_BRUSH_MV / 1000.0f);
  float cool  = (t_c - (float)TH_T_AMB_C) / ((float)TH_R_TH_X100 / 100.0f);
  t_c += (p - cool) * dt / (float)TH_C_TH;
  if (t_c < 0.0f)   t_c = 0.0f;
  if (t_c > 250.0f) t_c = 250.0f;
  mc_temp_x10 = (int32_t)(t_c * 10.0f + 0.5f);
  mc_r_mohm   = (int32_t)(r * 1000.0f);
  mc_p_loss   = (int32_t)(p + 0.5f);

  th_pct = mc_temp_x10 * 1000 / 1500;
  if (th_pct < 0) th_pct = 0;
  if (th_pct > 1000) th_pct = 1000;
  th_hot = (mc_temp_x10 > 1300) ? 1 : 0;
  {
    float pnet = p - cool;
    if (pnet > 0.5f)
    {
      th_eta = (int32_t)((float)(1500 - mc_temp_x10) * (float)TH_C_TH / (pnet * 10.0f));
      if (th_eta < 0) th_eta = 0;
      if (th_eta > 9999) th_eta = 9999;
    }
    else th_eta = 0;
  }
}

volatile int32_t  mc_i_ref    = 0;
volatile uint32_t mc_duty     = 0;
volatile uint32_t mc_rms      = 0;
static uint32_t mc_rms_sq     = 0;
volatile uint32_t mc_peak     = 0;
volatile uint32_t mc_pot_raw  = 0;
volatile uint32_t mc_inverter_on = 0;
volatile mc_trip_t mc_trip    = TRIP_NONE;
static volatile uint8_t calx_trip_seen = 0u;  /* авария была между шагами калибровки */

volatile int32_t pid_kp = 300, pid_ki = 110, pid_kd = 260;
/* Ручные коэффициенты живут ОТДЕЛЬНО от pid_kp/ki/kd.
   pid_kp/ki/kd теперь показывают «что действует сейчас», их пишет автомат,
   и раньше из-за этого ручной режим стартовал с авто-значений. */
volatile int32_t kp_user = 300, ki_user = 110, kd_user = 260;
/* Контур тока — рабочая точка 03.12.2026: 300/400 (так во всех логах).
   Прежний дефолт 5/250 из старого архива делал контур почти разомкнутым,
   и после CF мотор остался бы без нормального регулирования тока. */
volatile int32_t ci_kp  = 300, ci_ki  = 400;

/* NC — нелинейный (быстрый) коэффициент контура тока: при ошибке больше
   NC-порога считать с умноженным CP, чтобы ток выходил на предел за такты,
   а не за секунду. NT — порог в процентах от уставки, NM — множитель
   в десятых (20 = ×2.0). Отключается командой NC0. */
volatile uint8_t  nc_en  = 0;
volatile uint32_t nc_thr = 15;
volatile uint32_t nc_mul = 20;

volatile uint8_t  json_mode = 1;
volatile uint8_t  current_prot_mode = 0;
volatile uint8_t  pid_auto = 1;
volatile uint8_t  mc_zone_dump_req = 0;   /* запрос выдачи таблицы зон */
volatile uint32_t rpm_filt_shift = 2;     /* FR — сдвиг фильтра оборотов */
volatile uint32_t derr_filt_shift = 2;    /* FD — сдвиг фильтра D-звена   */
volatile uint32_t speed_loop_div = 2;      /* SL — делитель контура скорости (рабочая точка 03.12.2026) */
volatile uint8_t  pid_ripple = 1;
volatile uint8_t  torque_limit = 1;
volatile uint8_t  thermal_enable = 1;   /* I²t — включён по умолчанию */
volatile uint8_t  max_enable     = 1;   /* быстрый пик — включён по умолчанию */
volatile uint8_t  hw_enable = 1;   /* HW — аппаратная защита BKIN разрешена */
volatile uint32_t arm_delay_ms = 3000;   /* AD — авторазблокировка после старта */
static uint8_t   arm_auto_done = 0;
volatile uint8_t  inverter_sw = 0;
/* UL — разрешение выхода после подачи питания. При старте 0: тумблер и ON
   игнорируются, пока с панели не придёт UL1. Защита от пуска «само собой»,
   если тумблер оставили включённым. */
volatile uint8_t  mc_armed = 0;
volatile uint8_t  rpm_virt_sw = 0;
volatile uint32_t rpm_virt = RPM_MIN;

/* Рабочий диапазон оборотов — настраивается из тюнера (команды RL/RH).
   RPM_MIN/RPM_MAX остаются ПОТОЛКОМ ЖЕЛЕЗА и границами проверок: рабочий
   диапазон только сужается внутри них, расширить его командой нельзя. */
volatile uint32_t rpm_lo = RPM_MIN;
volatile uint32_t rpm_hi = RPM_MAX;

volatile uint32_t current_limit = CURRENT_LIMIT;
volatile uint32_t current_limit_set = CURRENT_LIMIT;   /* задаётся командой CL */

/* Предел скважности ШИМ, проценты (1..90). 0 = не ограничено.
   Это защита от разноса: если энкодер откажет и обороты «пропадут»,
   контур скорости пойдёт вверх, но упрётся в этот потолок и мотор
   не разгонится выше скорости, соответствующей этой скважности.
   Задаётся командой DL, живёт в Cfg_t.rsv2 — размер записи не меняется,
   миграция старых настроек остаётся прежней. */
volatile uint8_t  duty_lim_pct = 0;
volatile uint32_t cl_min_abs = 458;   /* пол току (отсчёты АЦП, ~0.6 А):
                                         нижняя граница, до которой PA3 может
                                         опустить порог. АБСОЛЮТНАЯ, а не процент:
                                         иначе при смене CL пол разъезжался и
                                         душил двигатель ниже холостого хода. */
volatile uint32_t pause_time_ms = OVERLOAD_RETRY_MS;
volatile uint32_t ss_step = 25;   /* было 6: подъём за 2 с вместо 8 */
volatile uint32_t ramp_step_up = 10;
volatile uint32_t ramp_step_down = 30;
volatile uint32_t line_voltage = 230;

/* --- Датчик напряжения в модели: перевод шкалы и потолок (UK/UH) --------
   kФ и R в CAL откалиброваны против расчётного U = duty·UV·1.41, а он под
   нагрузкой завышает напряжение в 1.5–1.7 раза (лог 05-09-36: расчёт 43 В
   при измеренных 26.4 В). Поэтому измеренные вольты нельзя отдавать модели
   как есть: их надо привести в ту же шкалу, в которой живут kФ и R.
   u_model = umv · UK/1000. UK подобран по точке, где снималась автонастройка;
   UK=0 — модель принудительно на расчёте, датчик только диагностика.

   UH — потолок по ИЗМЕРЕННОМУ напряжению, дВ (600 = 60 В, 0 = выключен).
   Это защита от разноса: если модель ослепла и контур просит всё больше
   тока, напряжение на клеммах лезет вверх и упирается в UH — скважность
   срезается. Датчик мёртв (u_valid=0) — остаётся прежний бэкстоп по
   скважности (DL и SP1). */
/* 0 — модель всегда на расчёте, даже если датчик живой и UO0. */
/* 1 — модель берёт U с датчика (включено после перекалибровки AT 14-11). */
#define USENS_MODEL_FROM_SENSOR 1u
volatile uint32_t u_scale_pm = 1480u;
volatile int32_t  u_hi_dv    = 600;

/* Измеренное напряжение в шкале модели, дВ. Единая точка пересчёта:
   и модель, и кросс-проверка SP2 обязаны видеть одно и то же. */
static int32_t u_meas_scaled_dv(void)
{
  int32_t u = u_flt_init ? u_sens_flt_dv : mc_u_dv;
  if (u_scale_pm == 0u) return u;
  return (int32_t)(((int64_t)u * (int64_t)u_scale_pm) / 1000LL);
}

/* --- Расчётное напряжение клемм для модели (UO1) -------------------------
   Эмпирика (лог 12-07-01, 700 об/мин, 0.65 А): старое duty·UV150·√2 даёт
   18.4 В, датчик 18.5 В — совпадает. Поправки на просадку шины (14 В/А) и
   диод (0.7·(1−d)) занижали U до 11 В и давали «срыв»: модель считала
   700 об/мин, реально было ~1430. Заводская kФ калибрована под старую
   формулу, поэтому оставляем её; датчик — диагностика. */
static int32_t calc_u_dv(uint32_t duty_pm, int32_t i_cnt)
{
  (void)i_cnt;
  return (int32_t)(((uint64_t)duty_pm * line_voltage * 141ULL) / 1000ULL / 10ULL);
}
volatile uint8_t  mc_cfg_save_req = 0;
volatile uint8_t  mc_cfg_reset_req = 0;   /* CF — стереть конфиг и перезагрузиться */
volatile uint8_t  mc_cfg_save_out = 0u;   /* результат последней записи Flash */
volatile uint32_t mc_cfg_save_crc = 0u;   /* CRC записанного профиля автомата */
volatile uint8_t  mc_hunt_dump_req = 0u;  /* HG — выдать профиль автомата */
volatile uint32_t last_cmd_ms = 0;        /* признак живой связи с ПК */

/* --- Режим разомкнутого контура (отладка) ------------------------------
   Оба контура и защита энкодера отключены: ШИМ задаётся напрямую с
   терминала или потенциометром. Токовая защита ПРОДОЛЖАЕТ работать —
   без неё ошибка в задании ШИМ уходит прямо в ключ. */
volatile uint8_t  ol_mode = 0;    /* 0 — обычный, 1 — разомкнутый */
volatile uint32_t ol_duty = 0;    /* задание ШИМ в промилле, 0..PWM_MAX */
volatile uint8_t  ol_pot  = 0;    /* 1 — ШИМ задаётся потенциометром */

/* --- тяговый режим ---------------------------------------------------- */
volatile uint8_t  tq_mode    = 0;
volatile uint32_t tq_rpm_cap = TQ_CAP_DEF;
volatile uint32_t tq_band    = TQ_BAND_DEF;
volatile uint32_t tq_dz      = TQ_DZ_DEF;
volatile uint32_t tq_rate    = TQ_RATE_DEF;
volatile uint32_t tq_imax    = 0;        /* 0 = брать current_limit_set */
volatile uint32_t tq_floor   = TQ_FLOOR_DEF;
volatile uint32_t tq_hold_ms = TQ_HOLD_DEF;

/* СЫРОЕ задание с PA3, без пола CN. В режиме оборотов пол нужен, в тяге
   он превращает ручку в неотпускаемую педаль: ток не уходит в ноль. */
static volatile uint32_t tq_pot_raw = 0;
static int32_t  tq_ref_ramp = 0;   /* текущий ток после рампы */
static uint32_t tq_ramp_us  = 0;
static uint32_t tq_hold_us  = 0;
static uint32_t peak_frames = 0;   /* счётчик блоков под пиковым током */
static uint32_t boost_us    = 0;   /* накопленное время форсажа, мкс */
static uint32_t boost_rest  = 0;   /* пауза между форсажами, мкс */
volatile uint32_t boost_time_ms = 300;   /* BT — длительность форсажа, мс */

/* внутреннее */
static int32_t  i_filt_fx = 0;
static int32_t  i_offset  = 0;        /* КАЛИБРОВКА НУЛЯ датчика — новое */
static int32_t  i_off_acc = 0;
static uint32_t i_off_n   = 0;
static uint8_t  i_off_done = 0;

static int32_t  rpm_ramp    = RPM_MIN;
static int32_t  rpm_target  = RPM_MIN;
static int32_t  rpm_filt_fx = 0;

static int32_t  sp_integral_fx = 0;
static int32_t  sp_err_prev_fx = 0;
static int32_t  sp_err_filt_fx = 0;
static int32_t  ci_integral_fx = 0;

static uint32_t cl_from_pot = 0;
static uint32_t soft_start  = 0;
static uint32_t thermal_integral = 0;
static uint32_t oc_frames = 0;
static uint32_t trip_time_ms = 0;
static uint32_t start_tick = 0;
static uint32_t on_tick = 0;
static uint32_t pot_prev = 0;
static int32_t  pot_dir = 0;
static uint32_t pot_zero_tick = 0;
static uint32_t btn_raw_prev = 1;
static uint32_t btn_deb_tick = 0;
static uint8_t  start_prev  = 0u;   /* прошлое состояние запроса пуска */
static uint32_t tick_cnt = 0;
static uint32_t ramp_last_us = 0;
static uint32_t telem_last_us = 0;
static uint32_t loop_alive_us = 0;
static uint32_t enc_fault_us = 0;

/* Двойной буфер JSON. Кадр доходит до ~1200 Б (профиль mk/mi/md/bk/
   bki/bkd/mcf + 7-значные счётчики), поэтому 1024 не хватало: snprintf
   обрезал его, и телеметрия замолкала — панель писала «STM молчит»
   (03.12.2026). Размер общий с tx_buf в mc_wifi.c — TELEM_FRAME_MAX. */
static char sbuf[2][TELEM_FRAME_MAX];
static uint8_t jsel = 0;
static uint8_t txbuf[2][64 + 512];    /* двойной буфер O-кадров: заголовок + сэмплы */
static uint8_t txsel = 0;
static int16_t diff[ADC_HALF_SETS];

/* ==========================================================================
 *  КОНФИГУРАЦИЯ ВО FLASH
 *
 *  ИСПРАВЛЕНО: раньше Cfg_Save() вызывался прямо из прерывания USB. Стирание
 *  страницы — 20..40 мс с остановом конвейера, и всё это время контур
 *  управления стоял, а ШИМ держал последнее заполнение. Теперь команда 'w'
 *  только поднимает флаг; запись идёт в главном цикле и ТОЛЬКО когда
 *  двигатель остановлен.
 * ========================================================================== */
#define CFG_MAGIC      0x4D4F5437u     /* "MOT7" — без дисплея, TIM1_BKIN; сброс старых настроек */
#define CFG_FLASH_ADDR 0x0801FC00u     /* последняя страница 1 КБ F103C8 */

typedef struct
{
  uint32_t magic;
  int32_t  kp, ki, kd;
  int32_t  cikp, ciki;
  uint8_t  prot_mode, pid_auto, pid_ripple, torque_limit;
  uint8_t  thermal_en, max_en, rsv1, rsv2;
  uint32_t climit, pause_ms, ss_step, ramp_up, ramp_down, line_v;
  int32_t  z_rpm[ZONES_N], z_kp[ZONES_N], z_ki[ZONES_N], z_kd[ZONES_N];
  /* Резерв под раскладку дисплея в экспериментальном проекте. В итоговом
     (без дисплея) не используется; поле сохранено, чтобы не сдвигать
     смещения остальных настроек. 12 слотов × 9 байт = 108 байт. */
  uint8_t  disp_reserved[12][9];
  uint32_t cl_min_abs;
  /* Тяговый режим — тоже в конец, чтобы не сдвигать старые поля */
  uint8_t  tq_mode;
  uint32_t tq_cap, tq_band, tq_dz, tq_rate, tq_imax, tq_floor, tq_hold;
  uint32_t bt;   /* длительность форсажа, мс — переживает перепрошивку */
  uint32_t rlo, rhi;   /* рабочий диапазон оборотов — дописан в конец */
  /* Нелинейный CP — дописан в конец. Старые записи без этих полей
     читаются по прежнему размеру и получают значения по умолчанию. */
  uint32_t nc_en, nc_thr, nc_mul;
  /* Фильтры и делитель контура скорости — тоже дописаны в конец. */
  uint32_t sl, fr, fd;
  /* Состояние тумблера аппаратной защиты (HW0/HW1) — по просьбе владельца. */
  uint32_t hw_en;
  uint32_t crc;
} Cfg_t;

static uint32_t cfg_crc_n(const Cfg_t *c, uint32_t len)
{
  const uint8_t *p = (const uint8_t *)c;
  uint32_t crc = 0xA5A5A5A5u;
  for (uint32_t i = 0; i < len - 4u; i++)
    crc = (crc << 5) ^ (crc >> 27) ^ p[i];
  return crc;
}

static uint32_t cfg_crc(const Cfg_t *c)
{
  return cfg_crc_n(c, (uint32_t)sizeof(Cfg_t));
}

/* Модельный профиль SP1/SP2 — отдельная запись в той же странице конфига,
   после Cfg_t. Старые прошивки её не писали: magic не совпадёт, останутся
   дефолты из инициализаторов. */
#define MODEL_CFG_MAGIC 0x4D4F4432u   /* "MOD2" — профиль версионирован */
/* Версия семантики запечённых дефолтов MK/MI/MD/MF/MR/MQ/MT. Поднимать
   КАЖДЫЙ раз, когда меняются значения в инициализаторах mc_model_*:
   иначе сохранённый во Flash профиль молча перекроет новую рабочую точку
   после перепрошивки (именно так пропала жёсткость 03.12.2026). */
#define MC_MODEL_FW_VER 2u
#define MODEL_CFG_OFF   768u          /* байт от начала страницы конфига */

typedef struct
{
  uint32_t magic;
  uint32_t kp_pm, ki_pm, kd_pm;
  uint32_t flags;   /* bit0 freeze, bit1 ripple_off, bit2 ff_off, bit3 tab_sel */
  uint32_t fw_ver;  /* версия профиля, для которой запись валидна */
  uint32_t crc;
} ModelCfg_t;

/* Отдельный блок профиля автомата: своя magic/версия/CRC, Cfg_t не меняется. */
#define HUNT_CFG_MAGIC 0x48554E54u   /* "HUNT" */
#define HUNT_CFG_VER   1u
#define HUNT_CFG_OFF   896u

typedef struct
{
  uint32_t magic;
  uint32_t version;
  uint32_t v[SP1_HUNT_CFG_N];
  uint32_t crc;
} HuntCfg_t;

volatile uint32_t sp1_hunt_cfg[SP1_HUNT_CFG_N] =
{
  1800u, 2000u, 10000u, 3u, 250u, 10u,
  80u, 30u, 45u, 500u, 20000u, 1000u,
  38u, 1200u, 3u, 800u, 20000u, 1000u,
  3u, 600000u, 120u, 0u
};
#define HCFG(i) sp1_hunt_cfg[(i)]

static uint32_t hunt_cfg_crc(const HuntCfg_t *h)
{
  const uint8_t *p = (const uint8_t *)h;
  uint32_t crc = 0xA55A5AA5u;
  for (uint32_t i = 0u; i < sizeof(HuntCfg_t) - 4u; i++)
    crc = (crc << 5) ^ (crc >> 27) ^ p[i];
  return crc;
}

void mc_hunt_cfg_defaults(void)
{
  static const uint32_t d[SP1_HUNT_CFG_N] =
  {
    1800u, 2000u, 10000u, 3u, 250u, 10u,
    80u, 30u, 45u, 500u, 20000u, 1000u,
    38u, 1200u, 3u, 800u, 20000u, 1000u,
    3u, 600000u, 120u, 0u
  };
  for (uint32_t i = 0u; i < SP1_HUNT_CFG_N; i++) sp1_hunt_cfg[i] = d[i];
  sp1_hunt_enable = 0u;
}

uint8_t mc_hunt_cfg_set(uint8_t index, uint32_t value)
{
  if (index >= SP1_HUNT_CFG_N) return 0u;
  sp1_hunt_cfg[index] = value;
  if (index == SP1_HCFG_HV)
  {
    sp1_hunt_enable = (value ? 1u : 0u);
    sp1_hunt_cfg[index] = sp1_hunt_enable;
  }
  return 1u;
}

static void hunt_cfg_load(void)
{
  const HuntCfg_t *h = (const HuntCfg_t *)(CFG_FLASH_ADDR + HUNT_CFG_OFF);
  if (h->magic != HUNT_CFG_MAGIC || h->version != HUNT_CFG_VER) return;
  if (h->crc != hunt_cfg_crc(h)) return;
  for (uint32_t i = 0u; i < SP1_HUNT_CFG_N; i++) sp1_hunt_cfg[i] = h->v[i];
  sp1_hunt_cfg[SP1_HCFG_HV] = sp1_hunt_cfg[SP1_HCFG_HV] ? 1u : 0u;
  sp1_hunt_enable = (uint8_t)sp1_hunt_cfg[SP1_HCFG_HV];
}

static uint32_t model_cfg_crc(const ModelCfg_t *m)
{
  const uint8_t *p = (const uint8_t *)m;
  uint32_t crc = 0xA5A5A5A5u;
  for (uint32_t i = 0; i < sizeof(ModelCfg_t) - 4u; i++)
    crc = (crc << 5) ^ (crc >> 27) ^ p[i];
  return crc;
}

/* Размер записи, сделанной прошлой версией прошивки (0 — запись битая):
   сначала без HW, затем без SL/FR/FD, затем совсем старая без NC. */
static uint32_t cfg_legacy_size(const Cfg_t *c)
{
  uint32_t cand[3];
  cand[0] = (uint32_t)sizeof(Cfg_t) - 4u;
  cand[1] = (uint32_t)sizeof(Cfg_t) - 16u;
  cand[2] = (uint32_t)sizeof(Cfg_t) - 28u;

  for (int i = 0; i < 3; i++)
  {
    uint32_t s = cand[i];
    if (s <= 8u) continue;
    const uint32_t *old_crc =
        (const uint32_t *)((const uint8_t *)c + s - 4u);
    if (cfg_crc_n(c, s) == *old_crc) return s;
  }
  return 0;
}

/* 1 = страница конфига реально существует. CFG_FLASH_ADDR — последняя
   страница 128-КБ области; на настоящем F103C8 (64 КБ) её нет, и любое
   обращение к ней — HardFault. Размер flash читается из системного
   регистра 0x1FFFF7E0 (в килобайтах). */
static uint8_t flash_ok = 0u;
static uint8_t cfg_mode_valid = 0u;   /* в конфиге есть режим/UO (метка) */

void mc_cfg_save(void)
{
  mc_cfg_save_out = 0u;
  mc_cfg_save_crc = 0u;
  if (mc_inverter_on || !flash_ok) return;   /* только на остановленном */

  Cfg_t cfg = {0};
  cfg.magic = CFG_MAGIC;
  cfg.kp = kp_user;  cfg.ki = ki_user;  cfg.kd = kd_user;
  cfg.cikp = ci_kp; cfg.ciki = ci_ki;
  cfg.prot_mode = current_prot_mode;
  cfg.pid_auto = pid_auto;
  cfg.pid_ripple = pid_ripple;
  cfg.torque_limit = torque_limit;
  cfg.thermal_en = thermal_enable;
  cfg.max_en = max_enable;
  cfg.climit = current_limit_set;
  cfg.pause_ms = pause_time_ms;
  cfg.ss_step = ss_step;
  cfg.ramp_up = ramp_step_up;
  cfg.ramp_down = ramp_step_down;
  cfg.line_v = line_voltage;
  for (int i = 0; i < ZONES_N; i++)
  {
    cfg.z_rpm[i] = zone_rpm[i]; cfg.z_kp[i] = zone_kp[i];
    cfg.z_ki[i]  = zone_ki[i];  cfg.z_kd[i] = zone_kd[i];
  }
  /* Раскладка дисплея больше НЕ пишется во Flash: источник истины —
     прошивка (mc_disp.c, страницы). Поле в структуре оставлено, чтобы
     не сдвигать смещения остальных настроек. */
  cfg.cl_min_abs = cl_min_abs;
  cfg.tq_mode = tq_mode;
  cfg.tq_cap = tq_rpm_cap;  cfg.tq_band = tq_band;
  cfg.tq_dz = tq_dz;        cfg.tq_rate = tq_rate;
  cfg.tq_imax = tq_imax;    cfg.tq_floor = tq_floor;
  cfg.tq_hold = tq_hold_ms;
  cfg.bt = boost_time_ms;   /* форсаж тоже переносится через перепрошивки */
  cfg.rlo = rpm_lo;  cfg.rhi = rpm_hi;   /* рабочий диапазон оборотов */
  cfg.nc_en = nc_en;  cfg.nc_thr = nc_thr;  cfg.nc_mul = nc_mul;
  cfg.sl = speed_loop_div; cfg.fr = rpm_filt_shift; cfg.fd = derr_filt_shift;
  cfg.hw_en = hw_enable;
  cfg.rsv2  = (uint8_t)duty_lim_pct;   /* предел скважности, % */
  /* Калибровка датчика напряжения — в резерве под раскладку дисплея
     (в этой прошивке он не используется): 4 Б gain + 4 Б offset. */
  memcpy(&cfg.disp_reserved[0][0], &u_gain_uv, 4);
  memcpy(&cfg.disp_reserved[0][4], &u_off_cnt, 4);
  /* Метка калибровки ставится только когда пройдены ОБЕ стадии — ноль и
     шкала. Иначе запись конфига без калибровки разрешала бы датчик молча. */
  {
    uint32_t ucal_magic = (u_cal_zero && u_cal_gain) ? 0x4C414355u : 0u;
    memcpy(&cfg.disp_reserved[1][0], &ucal_magic, 4);
  }
  cfg.disp_reserved[2][0] = spd_src;          /* 0/1/2 — режим */
  cfg.disp_reserved[2][1] = mc_u_force_calc;  /* UO */
  cfg.disp_reserved[2][2] = 0xA5u;            /* метка валидности */
  /* Датчик напряжения в модели: UK (перевод шкалы измеренных вольт в
     шкалу kФ/R) и UH (потолок по измеренному U, дВ). Своя метка, чтобы
     конфиг без этих полей не подсунул нули. */
  {
    uint16_t uk = (uint16_t)((u_scale_pm > 3000u) ? 3000u : u_scale_pm);
    int32_t  uh_tmp = u_hi_dv;
    if (uh_tmp < 0) uh_tmp = 0;
    if (uh_tmp > 6000) uh_tmp = 6000;
    uint16_t uh = (uint16_t)uh_tmp;
    memcpy(&cfg.disp_reserved[3][0], &uk, 2);
    memcpy(&cfg.disp_reserved[3][2], &uh, 2);
    cfg.disp_reserved[3][4] = 0x5Au;
  }
  cfg.crc = cfg_crc(&cfg);

  FLASH_EraseInitTypeDef f = {0};
  uint32_t err = 0;
  f.TypeErase   = FLASH_TYPEERASE_PAGES;
  f.PageAddress = CFG_FLASH_ADDR;
  f.NbPages     = 1;

  HAL_FLASH_Unlock();
  if (HAL_FLASHEx_Erase(&f, &err) == HAL_OK)
  {
    const uint32_t *p = (const uint32_t *)&cfg;
    for (uint32_t i = 0; i < sizeof(Cfg_t) / 4u; i++)
      HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, CFG_FLASH_ADDR + i * 4u, p[i]);

    /* Модельный профиль SP1/SP2 — отдельной записью после Cfg_t. */
    ModelCfg_t m = {0};
    m.magic = MODEL_CFG_MAGIC;
    m.kp_pm = mc_model_kp_pm;
    m.ki_pm = mc_model_ki_pm;
    m.kd_pm = mc_model_kd_pm;
    m.flags = (mc_model_freeze_scale ? 1u : 0u) |
              (mc_model_ripple_off   ? 2u : 0u) |
              (mc_model_ff_off       ? 4u : 0u) |
              (mc_model_tab_sel      ? 8u : 0u);
    m.fw_ver = MC_MODEL_FW_VER;
    m.crc = model_cfg_crc(&m);
    const uint32_t *pm = (const uint32_t *)&m;
    for (uint32_t i = 0; i < sizeof(ModelCfg_t) / 4u; i++)
      HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                        CFG_FLASH_ADDR + MODEL_CFG_OFF + i * 4u, pm[i]);

    /* Профиль автомата — отдельный блок со своей magic/CRC. */
    HuntCfg_t hc;
    for (uint32_t i = 0u; i < sizeof(HuntCfg_t) / 4u; i++)
      ((uint32_t *)&hc)[i] = 0xFFFFFFFFu;
    hc.magic = HUNT_CFG_MAGIC;
    hc.version = HUNT_CFG_VER;
    for (uint32_t i = 0u; i < SP1_HUNT_CFG_N; i++) hc.v[i] = sp1_hunt_cfg[i];
    hc.crc = hunt_cfg_crc(&hc);
    mc_cfg_save_crc = hc.crc;
    const uint32_t *ph = (const uint32_t *)&hc;
    for (uint32_t i = 0u; i < sizeof(HuntCfg_t) / 4u; i++)
      HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                        CFG_FLASH_ADDR + HUNT_CFG_OFF + i * 4u, ph[i]);
    mc_cfg_save_out = 1u;
  }
  HAL_FLASH_Lock();
}

static void cfg_load(void)
{
  const Cfg_t *c = (const Cfg_t *)CFG_FLASH_ADDR;
  uint32_t oldSize = 0;
  uint8_t has_nc, has_sl, has_hw;

  if (c->magic != CFG_MAGIC) return;

  if (c->crc != cfg_crc(c))
  {
    oldSize = cfg_legacy_size(c);
    if (!oldSize) return;                    /* битая запись — игнор */
  }

  /* has_nc: в записи есть блок NC; has_sl: есть SL/FR/FD; has_hw: есть
     сохранённое состояние тумблера HW. Старые записи получают дефолты. */
  has_nc = (oldSize == 0u ||
            oldSize >= (uint32_t)sizeof(Cfg_t) - 16u) ? 1u : 0u;
  has_sl = (oldSize == 0u ||
            oldSize >= (uint32_t)sizeof(Cfg_t) - 4u) ? 1u : 0u;
  has_hw = (oldSize == 0u) ? 1u : 0u;

  /* Каждое поле проверяется диапазоном: повреждённая ячейка не сможет
     задать невозможный порог тока или нулевой коэффициент */
  if (c->kp   >= 0 && c->kp   <= MC_PID_MAX) kp_user = c->kp;
  if (c->ki   >= 0 && c->ki   <= MC_PID_MAX) ki_user = c->ki;
  if (c->kd   >= 0 && c->kd   <= MC_PID_MAX) kd_user = c->kd;
  if (c->cikp >  0 && c->cikp <= 5000) ci_kp  = c->cikp;
  if (c->ciki >= 0 && c->ciki <= 5000) ci_ki  = c->ciki;
  if (c->prot_mode <= 3) current_prot_mode = c->prot_mode;
  pid_auto       = c->pid_auto     & 1u;
  pid_ripple     = c->pid_ripple   & 1u;
  torque_limit   = c->torque_limit & 1u;
  thermal_enable = c->thermal_en   & 1u;
  max_enable     = c->max_en       & 1u;
  if (c->climit   >= 50  && c->climit   <= 3000) current_limit_set  = c->climit;
  if (c->pause_ms >= 100 && c->pause_ms <= 30000) pause_time_ms  = c->pause_ms;
  if (c->ss_step  >= 1   && c->ss_step  <= 100)   ss_step        = c->ss_step;
  if (c->ramp_up  >= 1   && c->ramp_up  <= 100)   ramp_step_up   = c->ramp_up;
  if (c->ramp_down>= 1   && c->ramp_down<= 100)   ramp_step_down = c->ramp_down;
  if (c->line_v   >= 100 && c->line_v   <= 300)   line_voltage   = c->line_v;

  /* Таблица зон: каждое значение проверяется отдельно, битая ячейка
     оставит заводское значение, а не обнулит коэффициент */
  for (int i = 0; i < ZONES_N; i++)
  {
    if (c->z_rpm[i] >= 50 && c->z_rpm[i] <= RPM_MAX * 2) zone_rpm[i] = c->z_rpm[i];
    if (c->z_kp[i]  >= 0  && c->z_kp[i]  <= MC_PID_MAX)        zone_kp[i]  = c->z_kp[i];
    if (c->z_ki[i]  >= 0  && c->z_ki[i]  <= MC_PID_MAX)        zone_ki[i]  = c->z_ki[i];
    if (c->z_kd[i]  >= 0  && c->z_kd[i]  <= MC_PID_MAX)        zone_kd[i]  = c->z_kd[i];
  }
  mc_zones_fix();

  /* Калибровка датчика напряжения: gain (мкВ/отсчёт) и offset (отсчёты)
     лежат в резерве под раскладку дисплея. Диапазоны проверяем: мусор
     в пустой ячейке не должен сбить измерение. */
  {
    uint32_t umagic = 0;
    int32_t g = 0, o = 0;
    memcpy(&umagic, &c->disp_reserved[1][0], 4);
    memcpy(&g, &c->disp_reserved[0][0], 4);
    memcpy(&o, &c->disp_reserved[0][4], 4);
    /* Принимаем только целый набор: метка + обе величины в диапазоне.
       Одна годная величина из мусора калибровкой не считается. */
    if (umagic == 0x4C414355u &&
        g >= 10000 && g <= 1000000 &&
        o > -3000 && o < 3000)
    {
      u_gain_uv  = g;
      u_off_cnt  = o;
      u_cal_zero = 1u;
      u_cal_gain = 1u;
    }
  }

  /* Режим источника и UO — в резервных слотах с меткой. Старые записи
     метки не имеют: для них ниже сработают дефолты SP1/230/UO1. */
  if (c->disp_reserved[2][2] == 0xA5u)
  {
    cfg_mode_valid = 1u;
    if (c->disp_reserved[2][0] <= 2u) spd_src = c->disp_reserved[2][0];
    if (c->disp_reserved[2][1] <= 1u) mc_u_force_calc = c->disp_reserved[2][1];
  }

  /* UK/UH — своя метка в следующем слоте резерва. Без метки (конфиг,
     записанный до появления этих полей) остаются значения по умолчанию:
     UK=1480, UH=60 В. Мусор в слоте не должен ни менять шкалу модели,
     ни снимать потолок защиты. */
  if (c->disp_reserved[3][4] == 0x5Au)
  {
    uint16_t uk = 0u, uh = 0u;
    memcpy(&uk, &c->disp_reserved[3][0], 2);
    memcpy(&uh, &c->disp_reserved[3][2], 2);
    if (uk <= 3000u) u_scale_pm = (uint32_t)uk;
    if (uh <= 6000u) u_hi_dv    = (int32_t)uh;
  }

  /* Раскладку дисплея НЕ читаем из Flash: она живёт в прошивке.
     Поле в структуре осталось для совместимости смещений. */

  /* Пол по току (отсчёты АЦП) — поле дописано в конец структуры.
     Проверка диапазона: битая ячейка не должна задушить двигатель. */
  if (c->cl_min_abs >= 5 && c->cl_min_abs <= 3000)
    cl_min_abs = c->cl_min_abs;

  /* Тяговый режим — каждое значение с проверкой границ, иначе мусор
     из пустой Flash даст неуправляемый привод */
  /* Параметры тяги из Flash берём, а сам режим — нет: иначе после
     подачи питания привод сразу в тяге, и при ненулевой ручке PA3
     мотор тронется без команды. */
  tq_mode = 0;
  if (c->tq_cap  >= RPM_MIN && c->tq_cap <= RPM_MAX)   tq_rpm_cap = c->tq_cap;
  if (c->tq_band <= 2000u)                             tq_band    = c->tq_band;
  if (c->tq_dz   <= 500u)                              tq_dz      = c->tq_dz;
  if (c->tq_rate >= 1u && c->tq_rate <= 200u)          tq_rate    = c->tq_rate;
  if (c->tq_imax <= 3000u)                             tq_imax    = c->tq_imax;
  if (c->tq_floor<= 1000u)                             tq_floor   = c->tq_floor;
  if (c->tq_hold <= 600000u)                           tq_hold_ms = c->tq_hold;

  if (c->bt <= 5000u)   boost_time_ms = c->bt;   /* форсаж: 0=выкл, 100..5000 */

  /* Рабочий диапазон: проверяем и границы железа, и взаимный порядок —
     битая пара значений иначе обнулит размах задатчика. */
  if (c->rlo >= RPM_MIN && c->rhi <= RPM_MAX && c->rhi > c->rlo + 100)
  { rpm_lo = c->rlo; rpm_hi = c->rhi; }

  /* Нелинейный CP: в старых записях этих полей нет — остаются дефолты
     (выключен, 15 %, ×2.0). */
  if (has_nc)
  {
    if (c->nc_en  <= 1u)                        nc_en  = (uint8_t)c->nc_en;
    if (c->nc_thr >= 1u && c->nc_thr <= 100u)   nc_thr = c->nc_thr;
    if (c->nc_mul >= 10u && c->nc_mul <= 50u)   nc_mul = c->nc_mul;
  }

  /* Фильтры и делитель контура скорости: в записях без этих полей
     остаются значения прошивки (FR=2, FD=2, SL=16). */
  if (has_sl)
  {
    if (c->sl >= 1u && c->sl <= 32u)   speed_loop_div  = c->sl;
    if (c->fr >= 1u && c->fr <= 4u)    rpm_filt_shift  = c->fr;
    if (c->fd >= 1u && c->fd <= 4u)    derr_filt_shift = c->fd;
  }

  /* Состояние тумблера аппаратной защиты: сохраняется по просьбе
     владельца — при HW0 и после перезапуска защита остаётся отключённой. */
  if (has_hw && c->hw_en <= 1u) hw_enable = (uint8_t)c->hw_en;
  /* Предел скважности лежит в старом байте резерва, поэтому он есть
     в записях любой версии. 0 = не ограничено, больше 90 не бывает. */
  if (c->rsv2 <= 90u) duty_lim_pct = (uint8_t)c->rsv2;
}

static void model_cfg_load(void)
{
  const ModelCfg_t *m = (const ModelCfg_t *)(CFG_FLASH_ADDR + MODEL_CFG_OFF);
  if (m->magic != MODEL_CFG_MAGIC) return;
  if (m->crc != model_cfg_crc(m)) return;
  /* Профиль, записанный при другой версии дефолтов, не применяем:
     иначе после перепрошивки он молча перекроет запечённую точку. */
  if (m->fw_ver != MC_MODEL_FW_VER) return;

  if (m->kp_pm <= 2000u) mc_model_kp_pm = (uint16_t)m->kp_pm;
  if (m->ki_pm <= 2000u) mc_model_ki_pm = (uint16_t)m->ki_pm;
  if (m->kd_pm <= 2000u) mc_model_kd_pm = (uint16_t)m->kd_pm;
  mc_model_freeze_scale = (m->flags & 1u) ? 1u : 0u;
  mc_model_ripple_off   = (m->flags & 2u) ? 1u : 0u;
  mc_model_ff_off       = (m->flags & 4u) ? 1u : 0u;
  mc_model_tab_sel      = (m->flags & 8u) ? 1u : 0u;
  mc_model_cfg_loaded   = 1u;   /* профиль из Flash принят — видно в телеметрии */
}

/* Полный сброс настроек к заводским: стираем страницу конфигурации.
   Вызывается из главного цикла (не из прерывания USB) по флагу. */
void mc_cfg_reset(void)
{
  if (mc_inverter_on || !flash_ok) return;

  FLASH_EraseInitTypeDef f = {0};
  uint32_t err = 0;
  f.TypeErase   = FLASH_TYPEERASE_PAGES;
  f.PageAddress = CFG_FLASH_ADDR;
  f.NbPages     = 1;

  HAL_FLASH_Unlock();
  HAL_FLASHEx_Erase(&f, &err);
  HAL_FLASH_Lock();

  /* После стирания применить все текущие дефолты прямо в RAM —
     иначе до перезагрузки будут жить старые значения. Простейший путь:
     сохранить заново, что запишет дефолты, — но проще вызвать defaultы. */
  mc_zones_default();
  cl_min_abs = 458;
  current_limit_set = CURRENT_LIMIT;
  duty_lim_pct = 0;                /* предел скважности снимается */
  mc_hunt_cfg_defaults();
}

/* ==========================================================================
 *  АДАПТИВНЫЕ КОЭФФИЦИЕНТЫ
 *
 *  ИСПРАВЛЕН КОНФЛИКТ. Раньше Pid_AutoTune и Pid_RippleControl каждый кадр
 *  писали в одни и те же pid_kp/pid_kd: ripple добавлял +20 к Kd, autotune
 *  тут же тянул его назад к зональному значению. Оба были включены по
 *  умолчанию, поэтому коэффициенты жили своей жизнью и поведение
 *  не воспроизводилось.
 *
 *  Стало: единственный источник базы — зоны (или ручные значения), а
 *  ripple крутит МНОЖИТЕЛИ поверх базы. Они не спорят, а складываются.
 * ========================================================================== */
/* Зоны БОЛЬШЕ НЕ const: правятся с ПК командами Z<n><P|I|D|R><число>
   и сохраняются во Flash вместе с остальной конфигурацией. */
int32_t zone_rpm[ZONES_N] = {  150,  500, 1000, 2000, 4000, 6000 };
/* Рабочая точка 03.12.2026 (лог 11-05-58): узел 2000 = 2014/400/48.
   С запечёнными MK1600/MI1000/MD400 это даёт kp=3222, ki=400, kd=19 —
   уровень рабочей прошивки с энкодером. Узел 1000 оставлен заводским:
   данных для него нет, а SP1 ниже ~1000 об/мин всё равно не гоняем. */
int32_t zone_kp[ZONES_N]  = {  200,  180,  240, 2014,  350,  380 };
int32_t zone_ki[ZONES_N]  = {  100,   90,  110,  400,  140,  150 };
int32_t zone_kd[ZONES_N]  = {  120,  280,  260,   48,  180,  160 };

/* Значения «с завода» — для команды ZR */
/* Заводские значения — для ZR, у неё смысл «вернуть завод». */
static const int32_t zone_rpm_def[ZONES_N] = {  150,  500, 1000, 2000, 4000, 6000 };
static const int32_t zone_kp_def[ZONES_N]  = {  200,  180,  240,  300,  350,  380 };
static const int32_t zone_ki_def[ZONES_N]  = {  100,   90,  110,  130,  140,  150 };
static const int32_t zone_kd_def[ZONES_N]  = {  120,  280,  260,  200,  180,  160 };

/* Рабочая точка 03.12.2026 — отдельный набор для команды ZP.
   Отдельно от заводского, чтобы ZR оставалась именно сбросом к заводу,
   а рабочая точка поднималась осознанно одной командой. */
static const int32_t zone_kp_work[ZONES_N] = {  200,  180,  240, 2014,  350,  380 };
static const int32_t zone_ki_work[ZONES_N] = {  100,   90,  110,  400,  140,  150 };
static const int32_t zone_kd_work[ZONES_N] = {  120,  280,  260,   48,  180,  160 };

void mc_zones_work(void)
{
  for (int i = 0; i < ZONES_N; i++)
  {
    zone_rpm[i] = zone_rpm_def[i];
    zone_kp[i]  = zone_kp_work[i];
    zone_ki[i]  = zone_ki_work[i];
    zone_kd[i]  = zone_kd_work[i];
  }
}

void mc_zones_default(void)
{
  for (int i = 0; i < ZONES_N; i++)
  {
    zone_rpm[i] = zone_rpm_def[i]; zone_kp[i] = zone_kp_def[i];
    zone_ki[i] = zone_ki_def[i];   zone_kd[i] = zone_kd_def[i];
  }
}

/* Обороты зон обязаны строго возрастать: интерполяция делит на (r1-r0),
   и равные или убывающие узлы дали бы деление на ноль. */
void mc_zones_fix(void)
{
  for (int i = 0; i < ZONES_N; i++)
    zone_rpm[i] = clamp(zone_rpm[i], 50, RPM_MAX * 2);
  for (int i = 1; i < ZONES_N; i++)
    if (zone_rpm[i] <= zone_rpm[i - 1]) zone_rpm[i] = zone_rpm[i - 1] + 10;
}

static int32_t kp_base_fx = TO_FX(300), ki_base_fx = TO_FX(110), kd_base_fx = TO_FX(260);
int32_t kp_mul = 1000, kd_mul = 1000;              /* промилле, ripple */
static int32_t kp_act = 300, ki_act = 110, kd_act = 260;  /* действующие */

#define RIPPLE_WIN        12
#define RIPPLE_SPREAD_HI  120
#define RIPPLE_SPREAD_LO  30
#define RIPPLE_HOLD       25
static int32_t  ripple_win[RIPPLE_WIN] = {0};
static uint32_t ripple_idx = 0, ripple_hold = 0;

static void gains_update(int32_t rpm)
{
  if (pid_auto)
  {
    /* Интерполяция ВНУТРИ зоны, а не ступенькой: между узлами коэффициент
       меняется линейно, при переходе зоны нет скачка */
    int32_t a = (rpm < 0) ? -rpm : rpm;
    int i = 0;
    while (i < ZONES_N - 1 && a > zone_rpm[i]) i++;

    int32_t kp_t, ki_t, kd_t;
    if (i == 0 || a >= zone_rpm[ZONES_N - 1])
    {
      kp_t = zone_kp[i]; ki_t = zone_ki[i]; kd_t = zone_kd[i];
    }
    else
    {
      int32_t r0 = zone_rpm[i - 1], r1 = zone_rpm[i];
      int32_t w  = ((a - r0) << FX) / (r1 - r0);      /* 0..256 */
      kp_t = zone_kp[i-1] + (((zone_kp[i] - zone_kp[i-1]) * w) >> FX);
      ki_t = zone_ki[i-1] + (((zone_ki[i] - zone_ki[i-1]) * w) >> FX);
      kd_t = zone_kd[i-1] + (((zone_kd[i] - zone_kd[i-1]) * w) >> FX);
    }
    kp_base_fx = lp_fx(kp_base_fx, kp_t, 3);
    ki_base_fx = lp_fx(ki_base_fx, ki_t, 3);
    kd_base_fx = lp_fx(kd_base_fx, kd_t, 3);
  }
  else
  {
    /* Тот же фильтр, что в автомате: при переключении режима коэффициент
       не прыгает ступенькой, а переползает за ~10 тиков. Мотор не дёргается,
       но работает уже с ПОЛЬЗОВАТЕЛЬСКИМИ числами, а не с авто-снимком. */
    kp_base_fx = lp_fx(kp_base_fx, kp_user, 3);
    ki_base_fx = lp_fx(ki_base_fx, ki_user, 3);
    kd_base_fx = lp_fx(kd_base_fx, kd_user, 3);
  }

  /* На стоящем двигателе spread всегда 0, и ветка "мало пульсаций" гонит
     kp_mul к потолку 1600: коэффициенты уползают сами, ещё до пуска.
     Крутим множители только когда двигатель реально вращается. */
  if (pid_ripple && mc_inverter_on && rpm > 50 &&
      !(spd_act && mc_model_ripple_off))
  {
    if (ripple_hold > 0) ripple_hold--;
    else
    {
      ripple_win[ripple_idx] = (rpm < 0) ? -rpm : rpm;
      ripple_idx = (ripple_idx + 1u) % RIPPLE_WIN;

      int32_t mn = INT32_MAX, mx = 0;
      for (int i = 0; i < RIPPLE_WIN; i++)
      {
        if (ripple_win[i] < mn) mn = ripple_win[i];
        if (ripple_win[i] > mx) mx = ripple_win[i];
      }
      int32_t spread = mx - mn;

      /* Раскачка -> больше демпфирования, меньше усиления. И наоборот.
         Правим МНОЖИТЕЛИ, база остаётся за зонами/ручным режимом. */
      if (spread > RIPPLE_SPREAD_HI)
      {
        kd_mul += 60; kp_mul -= 60; ripple_hold = RIPPLE_HOLD;
      }
      else if (spread < RIPPLE_SPREAD_LO)
      {
        kd_mul -= 40; kp_mul += 40; ripple_hold = RIPPLE_HOLD;
      }
      kp_mul = clamp(kp_mul, 400, 1600);
      kd_mul = clamp(kd_mul, 400, 2500);
    }
  }
  else
  {
    /* Плавный возврат к 1.00: если бы просто обнулили, коэффициенты
       скакнули ступенькой и мотор дёрнулся бы на пуске. */
    kp_mul += (1000 - kp_mul) / 8;
    kd_mul += (1000 - kd_mul) / 8;
  }

  kp_act = (FROM_FX(kp_base_fx) * kp_mul) / 1000;
  ki_act =  FROM_FX(ki_base_fx);
  kd_act = (FROM_FX(kd_base_fx) * kd_mul) / 1000;

  /* Модельный режим: отдельный набор коэффициентов. Условие по spd_act,
     а не по spd_src: SP2 переключается на модель автоматически. */
  if (spd_act)
  {
    kp_act = (int32_t)(((int64_t)kp_act * mc_model_kp_pm) / 1000);
    ki_act = (int32_t)(((int64_t)ki_act * mc_model_ki_pm) / 1000);
    kd_act = (int32_t)(((int64_t)kd_act * mc_model_kd_pm) / 1000);
  }

  /* Наружу отдаём действующие значения — тюнер на ПК видит правду.
     В ручном режиме НЕ перетираем то, что прислал пользователь.
     Было (pid_auto || pid_ripple): подавление пульсаций (по умолчанию
     включено) крутит множители kp_mul/kd_mul и записывало результат
     обратно в pid_kp/ki/kd даже при pid_auto=0 — в ручном режиме
     коэффициенты «уползали» сами собой, выглядело как «нажал Ручной,
     а работает автомат». Пульсации продолжают работать через множители,
     база остаётся пользовательской. */
  /* Наружу всегда отдаём ДЕЙСТВУЮЩИЕ коэффициенты — и в авто, и в ручном.
     Ручные при этом остаются в kp_user/ki_user/kd_user и не перетираются. */
  pid_kp = kp_act; pid_ki = ki_act; pid_kd = kd_act;

  /* --- Бездатчиковый контур: мягче не делаем ----------------------------
     Здесь стояло уменьшение pid_kp/ki/kd на 40 % для модельного режима,
     но контур читает kp_act/ki_act/kd_act — уменьшение в работу не
     попадало, только в телеметрию (нашла проверка 30.11). Убрано, чтобы
     панель показывала то, что действует. Если понадобится уменьшать
     коэффициенты в модели — менять kp_act/ki_act/kd_act, отдельной
     правкой и с перенастройкой, а не одновременно с зоной и интегратором. */
}

/* ==========================================================================
 *  ВНЕШНИЙ КОНТУР: СКОРОСТЬ -> УСТАВКА ТОКА
 *
 *  Выход — ТОК, а не ШИМ. В этом вся суть переделки: контур скорости
 *  просит момент, а выдать его или упереться в предел — дело внутреннего
 *  контура. Поэтому «ограничение пускового тока», «тяговый режим» и
 *  «ограничение момента с PA3» — одно и то же действие: клип i_max.
 *
 *  Масштабы: умножение ДО деления, 64 бита — целочисленных обнулений нет.
 *  Анти-виндап — back-calculation: интеграл копится только если выход не
 *  в упоре либо ошибка толкает обратно в диапазон.
 * ========================================================================== */
/* 1 — сохранять прежнюю реакцию интегратора при новой частоте вызова
   (см. комментарий в месте накопления); 0 — физически честный интеграл.
   Переключено на 0: старая схема копила err*4.44 мс на каждом блоке АЦП,
   то есть интеграл шёл в 16 раз быстрее реального времени. Пока мёртвая
   зона была 2.5 % задания, это маскировалось (ошибка внутри зоны
   обнулялась). С абсолютной зоной 25 на 6000 об/мин интегратор упирался
   бы в предел за десятые доли секунды. Ki после переключения стал в
   16 раз «слабее» — подбирать заново. */
#define SP_INT_EQ_DIV   0

/* Предел ошибки для П- и Д-составляющих, об/мин. Общий: им пользуется и
   speed_loop(), и сброс памяти контура при смене источника (SP). */
#define SPEED_ERR_CLAMP 200

/* Мёртвая зона ошибки в модельном контуре, об/мин. Была долей задания
   (sp/40, не меньше 25): на 6000 она достигала 150 об/мин — больше
   наблюдавшегося смещения 78, и регулятор его не видел (запись 30.11).
   Фильтрованная оценка шумит на единицы об/мин, поэтому 25 хватает и на
   верхах; на низах поведение прежнее (там зона и была 25). */
#define MC_SP_DZ_RPM 25
/* Гистерезис тока удержания: floor включаем только при заметном недоборе
   оборотов, иначе при колебаниях уставки он дёргается каждый блок. */
#define MC_HOLD_HYST 30
/* Перелёт оборотов над заданием, при котором уставка тока сбрасывается
   в ноль: иначе при сбросе нагрузки контур не успевает снять напряжение,
   и мотор «газует» по инерции до тысяч об/мин. */
#define RPM_OVER_OK 150
#define RPM_OVER_HYST 100   /* SP2: выход из перелёта ниже set+100 */
#define RPM_OVER_RELEASE 150 /* SP1: тяга возвращается ниже set-150 */
/* SP1: мягкий подход и срез с упреждением на 1800+ об/мин. */
#define SP1_APPROACH_MIN_RPM        1800
#define SP1_APPROACH_BASE_CNT        250   /* ~0.30 А */
#define SP1_APPROACH_SLOPE_CNT_RPM     4   /* ~0.0048 А/об/мин */
#define SP1_OVER_LEAD_US          100000u /* 100 мс */
#define SP1_OVER_RATE_MAX          2000   /* об/мин/с */
#define SP1_OVER_RELEASE_HIGH        75   /* set-75 для 1800+ */
/* Автомат восстановления после раскачки (только SP1, HV1). */
#define SP1_HUNT_MIN_RPM          1800
#define SP1_HUNT_STABLE_MS        2000u
#define SP1_HUNT_WINDOW_MS        10000u
#define SP1_HUNT_EDGES_MIN        3u
#define SP1_HUNT_PEAK_ERR_RPM     250
#define SP1_HUNT_RAMP_DOWN_STEP   10   /* 10 об/мин за 40 мс = 250 об/мин/с */
#define SP1_HUNT_STOP_MEAS_RPM    80
#define SP1_HUNT_STOP_ENC_RPM     30
#define SP1_HUNT_STOP_HOLD_MS     500u
#define SP1_HUNT_STOP_TIMEOUT_MS  20000u
#define SP1_HUNT_RESTART_TIMEOUT_MS 20000u
#define SP1_HUNT_COOLDOWN_MS      10000u
#define SP1_HUNT_RESTARTS_MAX     3u
#define SP1_HUNT_RESTART_WINDOW_MS 600000u
#define SP1_HUNT_RESTARTS_CAP     16u
#define SP1_HUNT_TARGET_CHANGE_RPM 50
#define SP1_HUNT_MOTION_RPM        250
#define SP1_HUNT_CONFIRM_MS        300u
#define SP1_HUNT_DROP_RPM         180
#define SP1_HUNT_DROP_ENC_RPM      30
#define SP1_HUNT_DROP_CONFIRM_MS   500u

enum {
  SP1_HUNT_IDLE = 0, SP1_HUNT_DETECT, SP1_HUNT_DECEL,
  SP1_HUNT_WAIT_STOP, SP1_HUNT_RESTART, SP1_HUNT_COOLDOWN,
  SP1_HUNT_LOCKOUT
};

volatile uint8_t  sp1_hunt_enable = 0u;   /* HV1 — разрешить автомат */
static volatile uint8_t  sp1_hunt_state = SP1_HUNT_IDLE;
static volatile uint16_t sp1_hunt_events = 0u;
static volatile uint16_t sp1_hunt_restarts = 0u;
static volatile int32_t  sp1_hunt_req_rpm = 0;
static int32_t  sp1_hunt_resume_rpm = 0;
static int32_t  sp1_hunt_peak_i = 0;
static uint32_t sp1_hunt_stable_ms = 0u;
static uint32_t sp1_hunt_win_ms = 0u;
static uint32_t sp1_hunt_stop_ms = 0u;
static uint32_t sp1_hunt_restart_ms = 0u;
static uint32_t sp1_hunt_ramp_ms = 0u;
static uint32_t sp1_hunt_hold_ms = 0u;
static uint32_t sp1_hunt_t[SP1_HUNT_RESTARTS_CAP] = {0u};
static uint8_t  sp1_hunt_t_count = 0u;
static int32_t  sp1_hunt_base_req = 0;
static uint8_t  sp1_hunt_ti = 0u;
static uint16_t sp1_hunt_edges = 0u;
static int32_t  sp1_hunt_peak_err = 0;
static uint8_t  sp1_hunt_latch_prev = 0u;
static uint8_t  sp1_hunt_attempt = 0u;
static uint8_t  sp1_hunt_phase = 0u;
static uint32_t sp1_hunt_phase_ms = 0u;
static uint32_t sp1_hunt_motion_ms = 0u;
static uint32_t sp1_hunt_drop_ms = 0u;
static uint8_t  sp1_hunt_kick_active = 0u;
#define SP1_COAST_D_DEFAULT 600u
#define SP1_COAST_D_MIN     300u
#define SP1_COAST_D_MAX    1500u
#define SP1_COAST_WINDOW_US 100000u
#define SP1_COAST_FLOOR_RPM 300
#define SP1_COAST_FLOOR_TAU_US 2000000u

/* --- Чистая модель SP1: старт, пол и бэкстоп -------------------------- */
#define MC_SP1_MIN_RPM 400      /* ниже — только SP2/SP0 */
#define SP1_KICK_MS    1200u    /* максимум удержания стартового тока */
#define SP1_KICK_RPM   250      /* выше — модель наблюдаема, подхват снят */
#define SP1_KICK_NUM   3        /* ток подхвата = i_max*3/8 */
#define SP1_KICK_DEN   8
#define SP1_DUTY_LIM_PCT 15     /* страховка от разноса в SP1, % */
/* Тот же бэкстоп, но когда живой датчик напряжения даёт независимый
   потолок по U (UH): 15 % резало нагрузку — под 2 А мотору нужно 17-22 %
   скважности, и он проседал 2500 → 1700. Пока датчик в доверии, разрешаем
   25 %; если датчик отвалился, снова 15 % — там страхует только скважность. */
#define SP1_DUTY_LIM_SENS 25

/* --- SP1: детектор «тихого» стола ------------------------------------
   Модель при iref=0 не наблюдаема: она держит последнюю оценку и не
   видит, что вал встал. Контур, видя west > set, снимает ток — круг
   замыкается. Энкодер здесь ТОЛЬКО индикатор противоречия, в контур
   не входит. umv — второй, независимый признак на закрытом мосте.
   Реакция: сбросить оценку и фильтр, взвести подхват — контур снова
   подаст ток; если вал реально заклинен, сработают I²t/OC. */
#define SP1_STALL_HI_RPM      150     /* модель выше — подозрение на стол */
#define SP1_STALL_ENC_RPM     30      /* энкодер ниже — вал стоит */
#define SP1_STALL_DUTY        45      /* duty ниже (промилле) — мост закрыт */
#define SP1_STALL_I_CNT       200     /* |ток| ниже (~0.24 А) — момента нет */
#define SP1_STALL_EMF_DV      20      /* |umv| ниже 2 В — уверенно нет ЭДС (стенд) */
#define SP1_STALL_VETO_DV     30      /* |umv| выше 3 В — вал точно крутится */
#define SP1_STALL_US          400000u /* выдержка противоречия, мкс */

/* --- SP1: одна попытка восстановления после «тихого» стола ------------
   Пока попытка активна, модель удерживается в нуле, подхват не режется
   по mc_rpm_meas>=250, ток ограничен 3/8 предела. Одна попытка на событие;
   при неудаче — TRIP_STALL и ручной RS. */
#define SP1_RETRY_I_NUM       3
#define SP1_RETRY_I_DEN       8
#define SP1_RETRY_HOLD_US     800000u  /* держим ток после выхода на уровень */
#define SP1_RETRY_MAX_US      1200000u /* максимум на набор тока */
#define SP1_RETRY_MIN_RPM     60       /* ниже — это ещё не устойчивый пуск */
#define SP1_RETRY_MOTION_US   150000u  /* столько держать движение для успеха */
#define SP1_RETRY_MIN_EDGES   5u       /* свежих принятых периодов за окно */

/* Ошибка контура скорости ПОСЛЕ мёртвой зоны. Вынесено отдельно, чтобы сброс
   памяти контура (смена источника SP) инициализировал историю D этой же
   величиной: при обнулении в ноль фильтр D на первом такте выдаёт скачок
   на долю ошибки, которой на самом деле не было. */
static int32_t speed_err_dz(int32_t sp, int32_t meas)
{
  int32_t err = sp - meas;

  /* Бездатчиковый режим: оценка шумит на десятки-сотню оборотов, и регулятор
     гонял ток по этому шуму. Мёртвая зона: мелкие отклонения не отрабатываем
     вовсе — ток становится заметно спокойнее, платой служит потеря точности
     ровно на ширину зоны (2,5 % задания, но не меньше 40 об/мин). */
  if (spd_act)
  {
    /* Жёсткая абсолютная зона: внутри — ноль, снаружи ошибка проходит как
       есть. Мягкий вариант (вычитание зоны) на границе давал ступеньку и
       рывки под нагрузкой — оставлена проверенная жёсткая граница. */
    if (err < MC_SP_DZ_RPM && err > -MC_SP_DZ_RPM) err = 0;
  }
  return err;
}

static uint8_t rpm_over_latch = 0u;
static int32_t sp1_meas_prev = 0;
static int32_t sp1_dmeas_rpm_s = 0;
static uint8_t sp1_rate_valid = 0u;

/* Снимок срабатывания защёлки перелёта (rpm_over_latch 0→1): значения входа
   защиты в этот момент. Пишется в короткий кадр {"lt":[set,meas,dmeas,trip],
   "lcn":N} несколько раз подряд — панель успевает забрать его в CSV. Это
   только диагностика: порог и правило защёлки не меняются. */
static int32_t  lat_set   = 0;
static int32_t  lat_meas  = 0;
static int32_t  lat_dmeas = 0;
static int32_t  lat_trip  = 0;
static uint16_t lat_count = 0u;
static uint8_t  lat_hold  = 0u;

/* Насыщение исполнительного тракта (usens47): ШИМ упёрся в потолок
   (DL/SP1/UH), а ток не догоняет уставку контура. Контур скорости по этому
   признаку не копит интеграл в сторону ещё большего момента (условное
   интегрирование с учётом насыщения моста). Ставится на быстром такте,
   сбрасывается вместе с i_ref_slew. */
#define DUTY_SAT_MARGIN_CNT  2    /* до потолка ШИМ, тики (mc_duty: 0..PWM_MAX=900) */
#define DUTY_SAT_I_LAG_CNT   40   /* ток отстаёт от iref, отсчёты АЦП (I_CNT_PER_A=834 → ~0.05 А) */
static volatile uint8_t duty_tract_sat = 0u;

static int32_t speed_loop(int32_t sp, int32_t meas, int32_t i_max, uint32_t dt_us)
{
  int32_t err = speed_err_dz(sp, meas);

  /* Скорость изменения оценки: нужна для среза с упреждением. */
  if (spd_src == 1u && spd_act && dt_us > 0u)
  {
    if (!sp1_rate_valid)
    {
      sp1_meas_prev = meas;
      sp1_dmeas_rpm_s = 0;
      sp1_rate_valid = 1u;
    }
    else
    {
      int64_t rate = ((int64_t)(meas - sp1_meas_prev) * 1000000LL) / (int64_t)dt_us;
      if (rate >  (int64_t)SP1_OVER_RATE_MAX) rate =  (int64_t)SP1_OVER_RATE_MAX;
      if (rate < -(int64_t)SP1_OVER_RATE_MAX) rate = -(int64_t)SP1_OVER_RATE_MAX;
      sp1_meas_prev = meas;
      sp1_dmeas_rpm_s += ((int32_t)rate - sp1_dmeas_rpm_s) / 4;
    }
  }
  else
  {
    sp1_rate_valid = 0u;
    sp1_dmeas_rpm_s = 0;
  }

  /* Ошибка для П- и Д-составляющих ограничена SPEED_ERR_CLAMP.
     Сбой энкодера даёт на один отсчёт ошибку в тысячи об/мин, и ПИД честно
     её отрабатывает: на 4900 об/мин видели скачок уставки тока 0.56 -> 1.18 А
     (скважность 11 -> 27 %) из-за одной просадки "оборотов" до 3081.
     Реальная ошибка при разгоне и набросе нагрузки — 80…150 об/мин (медиана
     за прогон 12, 90-й процентиль 79), поэтому порог 200 её не задевает,
     а сбой режется в девять раз.
     Интегратор по-прежнему получает НАСТОЯЩУЮ ошибку: медленное накопление
     не страдает, гасится только мгновенный заброс. */
  /* В бездатчиковом режиме кламп шире: коэффициенты там снижены, и при
     большой просадке пропорциональной части не хватало — ток упирался
     в 1.2 А при пределе 2.4. Мёртвая зона при этом продолжает гасить
     мелкий шум, так что рябь на холостом не вернётся. */
  int32_t clamp_e = SPEED_ERR_CLAMP;
  int32_t err_c = err;
  if (err_c >  clamp_e) err_c =  clamp_e;
  if (err_c < -clamp_e) err_c = -clamp_e;

  /* P считаем по клампованной ошибке (защита от сбоя энкодера), а D — по
     НЕзажатой: при перелёте >200 об/мин ошибка упиралась в кламп, её
     производная обнулялась, и демпфер выключался ровно на пике выброса. */
  int32_t err_fx = TO_FX(err);
  sp_err_filt_fx += (err_fx - sp_err_filt_fx) >> (derr_filt_shift >= 1 ? derr_filt_shift : 1);
  int32_t d_fx = sp_err_filt_fx - sp_err_prev_fx;
  sp_err_prev_fx = sp_err_filt_fx;

  int32_t p_term = (int32_t)(((int64_t)err_c * kp_act * I_CNT_PER_A) / 1000000LL);
  int32_t i_term = (int32_t)(((int64_t)sp_integral_fx * ki_act * I_CNT_PER_A)
                             / 100000000LL);
  /* D — производная ошибки, поэтому делим на реальный шаг контура, а не
     на 1e6. При SL=16 (4432 мкс) старый вариант занижал D в 226 раз. */
  int32_t d_us = (int32_t)(dt_us ? dt_us : 4432u);
  int32_t d_term = (int32_t)(((int64_t)FROM_FX(d_fx) * kd_act * I_CNT_PER_A)
                             / d_us);
  /* Ограничение D: в SP0 сбой энкодера даёт производную в тысячи об/мин за
     вызов. Предел — три P-терма на полной ошибке: перелёт гасится, а
     одиночный выброс не выкручивает уставку. */
  {
    int32_t dlim = (int32_t)(((int64_t)SPEED_ERR_CLAMP * kp_act * I_CNT_PER_A)
                             / 1000000LL) * 3;
    if (dlim < 200) dlim = 200;
    if (d_term >  dlim) d_term =  dlim;
    if (d_term < -dlim) d_term = -dlim;
  }

  int32_t pd_term = p_term + d_term;

  /* На 1800+ об/мин ограничиваем только добавку P+D около задания.
     Интегратор остаётся базовым моментом для компенсации нагрузки. */
  if (spd_src == 1u && sp >= SP1_APPROACH_MIN_RPM && err >= 0)
  {
    int32_t available = i_max - i_term;
    if (available < 0) available = 0;

    int64_t boost = (int64_t)SP1_APPROACH_BASE_CNT +
                    (int64_t)SP1_APPROACH_SLOPE_CNT_RPM * (int64_t)err;
    if (boost > (int64_t)available) boost = (int64_t)available;
    if (pd_term > (int32_t)boost) pd_term = (int32_t)boost;
  }

  int32_t out     = i_term + pd_term;
  int32_t out_sat = clamp(out, 0, i_max);

  /* Условное интегрирование с учётом насыщения тракта: пока ШИМ в потолке
     и ток не догоняет iref, а ошибка скорости требует ещё момента (err>0),
     интеграл не накапливаем. Вниз (err<0) разряд идёт как раньше. */
  if (!(spd_src == 1u && rpm_over_latch && err > 0) &&
      !(spd_src == 1u && duty_tract_sat && err > 0) &&
      ((out == out_sat) ||
      (out > out_sat && err < 0) ||
      (out < out_sat && err > 0) ||
      /* Разрядка при отрицательном клипе выхода: без этих условий интегратор
         замирал на уровне |p_term|, и остаточный момент тянул перелёт. */
      (err < 0 && sp_integral_fx > 0) ||
      (err > 0 && sp_integral_fx < 0)))
  {
    /* интеграл в [об/мин * мс]. Внешний контур вызывается РАЗ в
       speed_loop_div блоков АЦП, и в speed_loop() передаётся реальный
       интервал между вызовами (BLOCK_DT_US * speed_loop_div). Прежняя
       схема копила 4.44 мс на каждом блоке АЦП и шла в 16 раз быстрее
       реального времени; SP_INT_EQ_DIV=1 это повторял. Теперь isc=1:
       интеграл физически честный, Ki стал в 16 раз «слабее» и
       подбирается заново. */
#if SP_INT_EQ_DIV
    int32_t isc = (int32_t)(speed_loop_div ? speed_loop_div : 4u);
#else
    int32_t isc = 1;
#endif
    {
      int32_t d = (int32_t)(((int64_t)err * (int64_t)dt_us * isc) / 1000LL);
      /* Разрядка симметрична накоплению. Множитель ×2 при медленном Ki
         давал релаксационные колебания: медленно заряжаем, вдвое быстрее
         сбрасываем — цикл ~2 с с ростом амплитуды под нагрузкой. */
      sp_integral_fx += d;
    }
    /* Предел интегратора — чтобы i_term мог дотянуться до i_max при любом
       Ki. Фиксированные ±2e6 при малом Ki давали потолок 0.96 А: под
       нагрузкой ток упирался, вал падал, интегратор оставался заряженным
       и потом бросал мотор в перерегулирование. */
    {
      int32_t ilim = 2000000;
      if (ki_act > 0)
      {
        int64_t l = ((int64_t)i_max * 100000000LL) /
                    ((int64_t)ki_act * (int64_t)I_CNT_PER_A);
        if (l < 2000000LL) l = 2000000LL;
        if (l > 20000000LL) l = 20000000LL;
        ilim = (int32_t)l;
      }
      /* Нижний предел 0: отрицательный интеграл бесполезен (выход всё равно
         клипуется в 0) и только задерживает набор тока после просадки. */
      sp_integral_fx = clamp(sp_integral_fx, 0, ilim);
    }
  }
  return out_sat;
}

/* ==========================================================================
 *  ВНУТРЕННИЙ КОНТУР: ТОК -> ШИМ
 *
 *  ПИ-регулятор на каждом блоке АЦП (~3.6 кГц, шаг 277 мкс). Именно он делает пусковой ток
 *  безопасным по построению: сколько бы ни просил контур скорости, ШИМ
 *  поднимается ровно до того уровня, при котором ток равен уставке.
 * ========================================================================== */
/* Порог быстрого среза: насколько ток должен превысить уставку, чтобы
   ключ закрылся немедленно (≈0.15 А при 834 отсчёта на ампер). */
#define I_CUT_CNT   125

/* Ограничение нарастания уставки тока: 170 отсчётов за БЛОК АЦП (277 мкс),
   то есть 0.204 А за блок — около 0.74 А/мс при 834 отсчётах на ампер.
   Скачок с 0.6 до 2.25 А растягивается примерно на 2.3 мс, одиночный сбой
   энкодера защиту выбить не успевает. Применяется на КАЖДОМ блоке, а не
   раз в такт контура скорости: внешний ПИД выдаёт свою уставку раз в
   4.44 мс, а догоняет её i_ref_slew здесь, на быстром такте.
   Сбрасывается в control_reset(). */
#define I_REF_SLEW_MAX   170
static int32_t i_ref_slew = 0;

/* Уставка тока от внешнего контура: считается раз в такт контура (~225 Гц)
   и удерживается между обновлениями. На быстром такте блоков АЦП меняется
   только i_ref_slew, который догоняет её с ограничением I_REF_SLEW_MAX.
   Обнуляется в control_reset(). */
static int32_t sp_want = 0;
static int32_t sp_want_pid = 0;   /* выход ПИД до прямой связи — для телеметрии */
static volatile uint8_t sp_kick_reset = 0u;  /* останов по ручке: сбросить подхват */

/* Диагностика SP1-детектора «тихого» стола — только наблюдение. */
static volatile uint8_t  sp1_stall_cond  = 0u;
static volatile uint16_t sp1_stall_block = 0u;
static volatile uint32_t sp1_stall_ms    = 0u;
static volatile uint32_t sp1_stall_hits  = 0u;
static uint32_t          sp1_stall_us    = 0u;
static uint32_t          sp1_blk_since   = 0u;   /* начало шумной просадки условия */
static uint32_t          sp1_enc_prev_total = 0u;
static uint32_t          sp1_enc_prev_us    = 0u;
static uint32_t          sp1_i_over_us      = 0u;  /* ток выше порога — с какого времени */
static uint32_t          u_last_ok_us       = 0u;  /* последний достоверный блок датчика */
static int32_t           u_emf_fast_dv      = 0;   /* короткий EMA для veto движения */
static uint8_t           u_emf_fast_init    = 0u;
static volatile int32_t  sp1_dbg_ue   = 0;
static volatile uint8_t  sp1_dbg_uev  = 0u;
static volatile uint32_t sp1_dbg_efr  = 0u;
static volatile uint32_t sp1_dbg_iov  = 0u;

/* Одна попытка восстановления SP1: 0 — нет, 1 — активна, 2 — неудача. */
enum { SP1_RETRY_IDLE = 0, SP1_RETRY_ACTIVE = 1, SP1_RETRY_FAILED = 2 };
static uint8_t  sp1_retry_state       = SP1_RETRY_IDLE;
static uint8_t  sp1_retry_attempts    = 0u;
static uint8_t  sp1_retry_current_ok  = 0u;
static uint8_t  sp1_retry_reason      = 0u;
static uint32_t sp1_retry_start_us    = 0u;
static uint32_t sp1_retry_current_us  = 0u;
static uint32_t sp1_retry_motion_us   = 0u;
static uint32_t sp1_retry_motion_ms   = 0u;
static uint32_t sp1_retry_edges_start = 0u;
static int32_t sp_ff       = 0;   /* последняя добавка прямой связи             */

/* Медленное среднее тока для прямой связи. Живёт в файловой области, а не
   внутри ветки: при возврате из аварии, тяги или разомкнутого контура старое
   среднее (например 1.5 А при фактическом нуле) дало бы добавку −0.5 А на
   первом же такте и придержало пуск. Сбрасывается в control_reset(). */
static int32_t i_ff_slow = 0;

/* --- Прямая связь по току: настройки --------------------------------------
   Добавка считается от отклонения тока от медленного среднего, а не от самого
   тока: в установившемся режиме отклонение равно нулю.
   Отклонение СГЛАЖИВАЕТСЯ отдельно (I_FF_DEV_SHIFT): сырое отклонение на ШИМ
   шумит и дёргает уставку, а сглаженное отстаёт всего на 3-4 вызова контура
   (~15 мс), что для наброса нагрузки незаметно.
   Мёртвая зона I_FF_THR_CNT = 0.05 А отсекает мелочь: шум датчика и пульсации
   тока не должны двигать уставку.
   I_FF_POS_ONLY = 1 — добавка работает только на наброс нагрузки. На сбросе
   нагрузки отрицательная добавка вместе с ПИД даёт провал тока, а ПИД и сам
   справляется: ошибка скорости там отрицательная, и он снижает уставку. */
#define I_FF_DEV_SHIFT   2                        /* EMA отклонения: 2^2 = 4 вызова */
#define I_FF_THR_CNT     (I_CNT_PER_A / 20)       /* 0.05 А в отсчётах АЦП         */
#define I_FF_POS_ONLY    1                        /* 1 — только наброс нагрузки    */
static int32_t ff_dev = 0;   /* сглаженное отклонение тока, отсчёты АЦП */

/* Мягкое выключение: при i_ref<=0 скважность убирается за ~8 циклов,
   а не обрывается одним шагом — ключ не запирается на пике тока.
   Флаг nc_hot — гистерезис нелинейного CP, чтобы он не мигал на пороге. */
static uint32_t cut_duty = 0;
static uint8_t  nc_hot   = 0;

static uint32_t current_loop(int32_t i_ref, int32_t i_meas,
                             int32_t duty_max, uint32_t dt_us)
{
  int32_t err = i_ref - i_meas;

  /* Уставка ноль — плавно убираем скважность. Без этого ключ
     запирался на пике тока (1.7 А), давая всплеск ЭМП. */
  if (i_ref <= 0)
  {
    ci_integral_fx = 0;
    if (cut_duty > 0)
      cut_duty -= (cut_duty + 7) / 8;
    return cut_duty;
  }

  /* Быстрый срез: ток выше уставки — закрываем ключ и разряжаем
     интегратор ускоренно, иначе он висит и продолжает подпирать ШИМ. */
  if (err < -I_CUT_CNT)
  {
    int32_t drop = (int32_t)(((int64_t)(-err) * (int64_t)dt_us) / 1000LL) * 4;
    ci_integral_fx -= drop;
    if (ci_integral_fx < 0) ci_integral_fx = 0;
    cut_duty = 0;
    return 0;
  }

  /* Нелинейный CP с гистерезисом: включается при ошибке больше порога,
     выключается при ошибке ниже 3/4 порога. На малых ошибках работает
     обычный CP, поэтому в зоне регулирования ничего не меняется. */
  int32_t kp_use = ci_kp;
  if (nc_en && i_ref > 0)
  {
    int32_t thr = i_ref * (int32_t)nc_thr;
    if (!nc_hot && (int32_t)err * 100 > thr)      nc_hot = 1;
    else if (nc_hot && (int32_t)err * 100 < thr * 3 / 4) nc_hot = 0;
    if (nc_hot) kp_use = (ci_kp * (int32_t)nc_mul) / 10;
  }
  else
  {
    nc_hot = 0;
  }

  int32_t p_term = (int32_t)(((int64_t)err * kp_use * PWM_MAX)
                             / (1000LL * I_CNT_PER_A));
  int32_t i_term = (int32_t)(((int64_t)ci_integral_fx * ci_ki * PWM_MAX)
                             / (1000000LL * I_CNT_PER_A));

  int32_t out     = p_term + i_term;
  int32_t out_sat = clamp(out, 0, duty_max);

  if ((out == out_sat) ||
      (out > out_sat && err < 0) ||
      (out < out_sat && err > 0))
  {
    ci_integral_fx += (int32_t)(((int64_t)err * (int64_t)dt_us) / 1000LL);
    ci_integral_fx = clamp(ci_integral_fx, 0, 3000000);
  }
  cut_duty = (uint32_t)out_sat;
  return (uint32_t)out_sat;
}

/* ==========================================================================
 *  ШИМ
 * ========================================================================== */
static void pwm_apply(uint32_t promille)
{
  if (promille > PWM_MAX) promille = PWM_MAX;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (promille * PWM_ARR) / 1000u);
}

static uint8_t rst_src = 0;     /* 1=пуск 2=стоп 3=off в цикле 4=init */
static uint16_t rst_cnt = 0;

/* ==========================================================================
 *  БЕЗДАТЧИКОВЫЙ ПУСК (экспериментально, по умолчанию ВЫКЛЮЧЕНО)
 *
 *  Зачем: без энкодера модель слепа на стоянке (противо-ЭДС нет) и на выбеге
 *  (мост закрыт). Поэтому пуск делается в разомкнутом контуре по току, а
 *  управление по модели передаётся только после того, как оценка несколько
 *  тактов подряд выглядит достоверной.
 *
 *  Стадии:
 *    PRECHARGE — мост закрыт, пауза, ток ноль;
 *    RAMP      — ток плавно поднимается до пускового значения;
 *    SEARCH    — ток держится, ждём противо-ЭДС и штатных оборотов;
 *    RUN       — управление у ПИД, оценка считается достоверной;
 *    FAULT     — не получилось: снять ШИМ и выставить защёлку.
 *
 *  Пока идёт пуск, ПИД скорости не управляет моментом: уставку тока задаёт
 *  автомат (mc_sl_i_cmd), а slew и контур тока остаются штатными.
 *
 *  ВКЛЮЧАТЬ ТОЛЬКО НА СТЕНДЕ: MC_SL_START_ENABLE 1. По умолчанию 0, поведение
 *  прошивки не меняется вообще.
 * ========================================================================== */
#define MC_SL_START_ENABLE       0u
/* 1 — принудительно работать от модели (spd_src = 1) при включённом автомате.
   По умолчанию 0: режим задаётся командой SP, как раньше. */
#define MC_SL_FORCE_MODEL        0u

#define MC_SL_PRECHARGE_MS       100u
#define MC_SL_RAMP_TIMEOUT_MS    2500u
#define MC_SL_SEARCH_TIMEOUT_MS  4000u
#define MC_SL_VALID_N            32u     /* подтверждений подряд для передачи */
#define MC_SL_LOST_N             20u     /* потерь подряд для возврата в SEARCH */

#define MC_SL_N_MIN              500     /* ниже этой оценки управление не отдаём
                                            (и задание ниже — тоже: рампа не поднимет
                                            уставку выше операторской, и ПИД сразу
                                            начнёт тормозить) */
#define MC_SL_I_VALID            ((3 * I_CNT_PER_A) / 4)    /* 0.75 А — минимум для достоверности */
#define MC_SL_I_RAMP             ((9 * I_CNT_PER_A) / 10)   /* 0.90 А — ток разгона   */
#define MC_SL_I_SEARCH           ((11 * I_CNT_PER_A) / 10)  /* 1.10 А — ток поиска    */
#define MC_SL_I_MAX              ((12 * I_CNT_PER_A) / 10)  /* 1.20 А — потолок пуска */
#define MC_SL_I_STEP             20      /* приращение уставки за такт контура, отсчёты */
#define MC_SL_E_MIN_V            5       /* минимальная противо-ЭДС для достоверности, В */
#define MC_SL_DRPM_MAX           300     /* предел скачка оценки за такт, об/мин */

typedef enum
{
  MC_SL_IDLE = 0,
  MC_SL_PRECHARGE,
  MC_SL_RAMP,
  MC_SL_SEARCH,
  MC_SL_RUN,
  MC_SL_FAULT
} mc_sl_state_t;

static mc_sl_state_t mc_sl_state = MC_SL_IDLE;
static int32_t  mc_sl_i_cmd = 0;      /* уставка тока на время пуска, отсчёты */
static uint32_t mc_sl_state_ms = 0;
static uint16_t mc_sl_valid_cnt = 0;
static uint16_t mc_sl_lost_cnt = 0;
static int32_t  mc_sl_prev_rpm = 0;

#if MC_SL_START_ENABLE
/* Идёт пуск (управление моментом у автомата, а не у ПИД). */
static uint8_t mc_sl_start_active(void)
{
  return (mc_sl_state == MC_SL_PRECHARGE ||
          mc_sl_state == MC_SL_RAMP ||
          mc_sl_state == MC_SL_SEARCH) ? 1u : 0u;
}
#endif

/* Сброс автомата. start_request = 1 — начинать пуск (вызывается из
   control_reset при старте), 0 — просто вернуть в покой. */
static void mc_sl_reset(uint8_t start_request)
{
  mc_sl_i_cmd    = 0;
  mc_sl_valid_cnt = 0u;
  mc_sl_lost_cnt  = 0u;
  mc_sl_prev_rpm  = 0;

#if MC_SL_START_ENABLE
  if (start_request)
  {
    mc_sl_state = MC_SL_PRECHARGE;
    mc_sl_state_ms = HAL_GetTick();
  }
  else
  {
    mc_sl_state = MC_SL_IDLE;
    mc_sl_state_ms = 0u;
  }
#else
  (void)start_request;
  mc_sl_state = MC_SL_IDLE;
  mc_sl_state_ms = 0u;
#endif
}

static void control_reset(uint8_t src)
{
  rst_src = src;  rst_cnt++;
  /* Автомат бездатчикового пуска: при старте (src==1) взводим его, иначе
     возвращаем в покой. Выключенный MC_SL_START_ENABLE просто держит IDLE. */
  mc_sl_reset((src == 1u) ? 1u : 0u);
  sp_integral_fx = 0;
  sp_err_prev_fx = 0;
  sp_err_filt_fx = 0;
  ci_integral_fx = 0;
  enc_fault_us = 0;
  soft_start = 0;
  oc_frames = 0;
  /* Старт со стоянки: модель не должна тащить в новый пуск старую
     оценку оборотов. Иначе в SP1/SP2 она может быть выше задания,
     ПИД видит «перелёт» и не даёт ток — мотор стоит, хотя задание есть.
     При пуске с вращающегося вала (энкодер > 30) оценку не трогаем. */
  if (src == 1u && mc_rpm_enc < 30 && mc_rpm_enc > -30)
  {
    mc_rpm_est  = 0;
    rpm_filt_fx = 0;
    mc_rpm_meas = 0;
    est_reset();
  }
  rpm_ramp = 100;      /* стартуем всегда со 100, ползём вниз по уставке */
  mc_duty = 0;
  mc_i_ref = 0;
  i_ref_slew = 0;      /* уставка тока тоже с нуля, иначе первый тик
                          после сброса даст скачок на старом значении */
  duty_tract_sat = 0u;
  sp_want = 0;         /* и удерживаемая уставка внешнего контура — тоже */
  sp_want_pid = 0;
  sp_ff = 0;
  i_ff_slow = 0;       /* среднее тока: иначе первый такт даст добавку
                          от прежнего тока при фактическом нуле */
  kp_mul = 1000; kd_mul = 1000;
  ripple_hold = 0;
  for (int i = 0; i < RIPPLE_WIN; i++) ripple_win[i] = 0;
  tq_ref_ramp = 0;
  tq_hold_us  = 0;
  tq_ramp_us  = mc_us();
  pwm_apply(0);
}

/* Запрос сброса памяти контура при ЯВНОЙ смене источника скорости (команда SP).
   Измеренные обороты меняются скачком: с энкодера на модель разница легко
   даёт сотни об/мин, и без сброса интегратор с дифференциатором отрабатывают
   этот скачок как настоящую ошибку — получается рывок уставки тока.
   Сам сброс выполняется НЕ здесь, а в speed_and_limits() на следующем такте
   контура, когда новое измерение уже посчитано. Иначе история D обнулилась бы
   до прихода нового mc_rpm_meas, и фильтр D на первом вызове выдал бы ложный
   импульс на долю свежей ошибки. Автопереключение в режиме SP2 этот сброс не
   вызывает: там решение принимается внутри контура, и рывок нежелателен. */
static volatile uint8_t sp_ref_reset_req = 0u;

void mc_speed_ref_reset(void)
{
  sp_ref_reset_req = 1u;
}

/* ==========================================================================
 *  АВАРИЯ
 *
 *  Раньше и пик, и I^2t, и режим 0 проверялись раз в кадр (~40 мс). Для
 *  силового ключа это вечность. Теперь пик ловится внутри обработки
 *  половины буфера — задержка ~2.9 мс, причём по каждому отсчёту.
 *
 *  Замечание по железу (схему не меняем): полностью аппаратный срыв ШИМ
 *  даёт только TIM1_BKIN, у TIM3 входа BREAK нет. Если однажды захотите
 *  абсолютную защиту — перенос ШИМ на TIM1_CH1 и компаратор шунта на BKIN.
 *  Код к этому готов: pwm_apply() — единственная точка выхода на ключ.
 * ========================================================================== */
/* --- Журнал аварий ---------------------------------------------------
   Последние 16 срабатываний: код, время с запуска и состояние привода
   в этот момент. Раньше был виден только текущий код защёлки, и после
   её сброса понять, что именно сработало, было невозможно. */
#define TRIP_LOG_N   16
typedef struct
{
  uint32_t ms;      /* HAL_GetTick() в момент срабатывания */
  int16_t  rpm;     /* обороты */
  uint16_t cur;     /* ток, отсчёты АЦП */
  uint16_t duty;    /* скважность, промилле */
  uint8_t  code;    /* mc_trip_t */
} TripLog_t;

static TripLog_t trip_log[TRIP_LOG_N];
static uint8_t   trip_log_pos = 0, trip_log_cnt = 0, trip_log_try = 0;
volatile uint8_t mc_trip_log_req = 0;   /* запрос выдачи журнала на ПК */

static void trip_log_add(mc_trip_t t)
{
  static uint32_t last_ms = 0;
  static uint8_t  last_code = 0xFF;
  uint32_t now = HAL_GetTick();

  if (t == TRIP_NONE) return;
  /* Один и тот же код не чаще раза в 200 мс: залипшая авария иначе
     вытеснит из журнала всё остальное. */
  if ((uint8_t)t == last_code && (now - last_ms) < 200u) return;

  TripLog_t *e = &trip_log[trip_log_pos];
  e->ms   = now;
  e->rpm  = (int16_t)mc_rpm_meas;
  e->cur  = (uint16_t)(mc_i_meas > 0 ? mc_i_meas : 0);
  e->duty = (uint16_t)mc_duty;
  e->code = (uint8_t)t;

  trip_log_pos = (uint8_t)((trip_log_pos + 1u) % TRIP_LOG_N);
  if (trip_log_cnt < TRIP_LOG_N) trip_log_cnt++;
  last_ms = now; last_code = (uint8_t)t;
}

/* Выдача журнала одной строкой JSON. Как и таблица зон, отправляется
   по запросу: и по USB, и по Wi-Fi, кто первый ответил — тот и снял флаг. */
static void trip_log_dump(void)
{
  static char lbuf[864];   /* 16 записей журнала аварий (~53 Б на запись) */
  int n = snprintf(lbuf, sizeof(lbuf), "{\"tlog\":[");
  uint8_t start = (uint8_t)((trip_log_pos + TRIP_LOG_N - trip_log_cnt) % TRIP_LOG_N);

  for (uint8_t k = 0; k < trip_log_cnt; k++)
  {
    const TripLog_t *e = &trip_log[(start + k) % TRIP_LOG_N];
    int m = snprintf(lbuf + n, sizeof(lbuf) - n,
                     "%s{\"c\":%u,\"ms\":%lu,\"r\":%d,\"i\":%u,\"d\":%u}",
                     k ? "," : "", (unsigned)e->code,
                     (unsigned long)e->ms, (int)e->rpm,
                     (unsigned)e->cur, (unsigned)e->duty);
    if (m <= 0 || n + m >= (int)sizeof(lbuf)) break;
    n += m;
  }
  n += snprintf(lbuf + n, sizeof(lbuf) - n, "]}\r\n");
  if (n <= 0 || n >= (int)sizeof(lbuf)) { mc_trip_log_req = 0; return; }

  uint8_t usb_ok  = (CDC_Transmit_FS((uint8_t *)lbuf, (uint16_t)n) == USBD_OK) ? 1u : 0u;
  uint8_t wifi_ok = mc_wifi_send(lbuf, (uint16_t)n);

  if (usb_ok || wifi_ok)     { mc_trip_log_req = 0; trip_log_try = 0; }
  else if (++trip_log_try >= 5u) { mc_trip_log_req = 0; trip_log_try = 0; }
}

static void trip_set(mc_trip_t t)
{
  if (t != TRIP_NONE && mc_cal_busy())   /* только в прогоне: иначе глушит авторестарт OC */
    calx_trip_seen = 1u;   /* защёлка: RS не скроет аварию от калибровки */
  trip_log_add(t);
  if (mc_trip == TRIP_NONE || t == TRIP_PEAK)
  {
    mc_trip = t;
    trip_time_ms = HAL_GetTick();
  }
  mc_duty = 0;
  pwm_apply(0);
  ci_integral_fx = 0;
  sp_integral_fx = 0;
  soft_start = 0;
}

/* Внешняя установка защёлки — для трипов, обнаруженных вне mc.c
   (например, сброс по watchdog, который виден только при старте) */
void mc_trip_set_external(mc_trip_t t) { trip_set(t); }

/* Шаг автомата пуска. Вызывается с такта контура (~225 Гц) из
   speed_and_limits(). Всё здесь медленное — быстрый такт АЦП не затрагивается. */
static void mc_sl_start_step(void)
{
#if MC_SL_START_ENABLE
  uint32_t now = HAL_GetTick();
  int32_t  i, e, drpm;
  uint32_t u;
  uint8_t  candidate;

  if (!mc_inverter_on || tq_mode || ol_mode)
  {
    mc_sl_reset(0u);
    return;
  }

  if (mc_trip != TRIP_NONE)
  {
    /* Авария. FAULT — защёлка автомата: она НЕ сбрасывается на следующих
       тактах с активной защёлкой, иначе после RS обычный ПИД молча подхватил
       бы привод. Выход из FAULT — только новый старт (control_reset(1)).
       Если авария случилась в RUN (привод уже работал), остаёмся в IDLE:
       дальше штатная логика защиты и авторестарта. */
    if (mc_sl_state != MC_SL_FAULT)
      mc_sl_state = mc_sl_start_active() ? MC_SL_FAULT : MC_SL_IDLE;
    mc_sl_i_cmd = 0;
    return;
  }

  /* Из IDLE пуск НЕ начинается сам: автомат взводится только командой старта
     (control_reset(1)). Иначе после аварии или ручного сброса привод молча
     пошёл бы в разгон заново. */

  /* --- Достоверность оценки модели: ток достаточен, противо-ЭДС заметна,
     обороты выше порога, скачок оценки правдоподобен. --- */
  i = (mc_i_meas < 0) ? -mc_i_meas : mc_i_meas;
  u = (uint32_t)(((uint64_t)mc_duty * line_voltage * 141ULL) / 1000ULL / 100ULL);
  /* Та же температурная поправка R, что в est_rpm: на прогретом моторе
     порог MC_SL_E_MIN_V не должен считаться по холодному R. */
  float r_eff = r_eff_ohm();
  e = (int32_t)u - (int32_t)(((float)i * r_eff) / (float)I_CNT_PER_A);

  drpm = mc_rpm_est - mc_sl_prev_rpm;
  if (drpm < 0) drpm = -drpm;
  mc_sl_prev_rpm = mc_rpm_est;

  candidate = (i >= MC_SL_I_VALID && e >= MC_SL_E_MIN_V &&
               mc_rpm_est >= MC_SL_N_MIN && drpm <= MC_SL_DRPM_MAX) ? 1u : 0u;

  if (candidate)
  {
    if (mc_sl_valid_cnt < MC_SL_VALID_N) mc_sl_valid_cnt++;
  }
  else mc_sl_valid_cnt = 0u;

  switch (mc_sl_state)
  {
    case MC_SL_PRECHARGE:
      mc_sl_i_cmd = 0;
      if ((now - mc_sl_state_ms) >= MC_SL_PRECHARGE_MS)
      {
        mc_sl_state = MC_SL_RAMP;
        mc_sl_state_ms = now;
      }
      break;

    case MC_SL_RAMP:
      if ((now - mc_sl_state_ms) >= MC_SL_RAMP_TIMEOUT_MS)
      {
        mc_sl_state = MC_SL_FAULT;
        mc_sl_i_cmd = 0;
        trip_set(TRIP_ENC);     /* нет отклика по скорости — мотор не стронулся */
        break;
      }

      if (mc_sl_i_cmd < MC_SL_I_RAMP)
      {
        mc_sl_i_cmd += MC_SL_I_STEP;
        if (mc_sl_i_cmd > MC_SL_I_RAMP) mc_sl_i_cmd = MC_SL_I_RAMP;
      }
      else
      {
        mc_sl_state = MC_SL_SEARCH;
        mc_sl_state_ms = now;
      }
      break;

    case MC_SL_SEARCH:
      if ((now - mc_sl_state_ms) >= MC_SL_SEARCH_TIMEOUT_MS)
      {
        mc_sl_state = MC_SL_FAULT;
        mc_sl_i_cmd = 0;
        trip_set(TRIP_ENC);
        break;
      }

      if (mc_sl_i_cmd < MC_SL_I_SEARCH)
      {
        mc_sl_i_cmd += MC_SL_I_STEP;
        if (mc_sl_i_cmd > MC_SL_I_SEARCH) mc_sl_i_cmd = MC_SL_I_SEARCH;
      }

      if (mc_sl_valid_cnt >= MC_SL_VALID_N && rpm_target >= MC_SL_N_MIN)
      {
        /* 1. СНАЧАЛА согласуем задание скорости с фактической: рампа стартует
              со 100 об/мин и к моменту передачи может быть далеко позади.
              Выше операторского задания не поднимаем — если вал разогнался
              больше, пусть ПИД штатно притормозит. Если задание снизили уже
              в SEARCH, рампа может остаться выше него — срезаем её к заданию,
              иначе ПИД получит уставку, которую оператор отменил. */
        {
          int32_t ms = mc_rpm_meas;
          if (ms > rpm_target) ms = rpm_target;
          if (rpm_ramp > rpm_target) rpm_ramp = rpm_target;
          if (rpm_ramp < ms) rpm_ramp = ms;
          mc_rpm_set = rpm_ramp;
        }

        /* 2. Только теперь считаем ошибку по ИТОГОВОМУ заданию: интегратор
              должен компенсировать P именно той ошибки, которую увидит первый
              вызов speed_loop(). Иначе будет рывок тока и D-импульс. */
        {
          int32_t err = speed_err_dz(mc_rpm_set, mc_rpm_meas);
          err = clamp(err, -SPEED_ERR_CLAMP, SPEED_ERR_CLAMP);

          sp_err_filt_fx = TO_FX(err);
          sp_err_prev_fx = TO_FX(err);
          sp_ff = 0;
          i_ff_slow = mc_i_meas;

          if (ki_act > 0)
          {
            int32_t p = (int32_t)(((int64_t)err * kp_act * I_CNT_PER_A) / 1000000LL);
            int32_t need = i_ref_slew - p;
            sp_integral_fx = (int32_t)(((int64_t)need * 100000000LL) /
                                       ((int64_t)ki_act * I_CNT_PER_A));
            sp_integral_fx = clamp(sp_integral_fx, -2000000, 2000000);
          }
          else sp_integral_fx = 0;
        }

        sp_want     = i_ref_slew;
        sp_want_pid = i_ref_slew;

        mc_sl_state = MC_SL_RUN;
        mc_sl_lost_cnt = 0u;
      }
      break;

    case MC_SL_RUN:
      if (!candidate)
      {
        if (++mc_sl_lost_cnt >= MC_SL_LOST_N)
        {
          /* Оценка пропала — назад в поиск, уставку не обнуляем. */
          mc_sl_state = MC_SL_SEARCH;
          mc_sl_state_ms = now;
          mc_sl_i_cmd = i_ref_slew;
          mc_sl_valid_cnt = 0u;
          mc_sl_lost_cnt = 0u;
        }
      }
      else mc_sl_lost_cnt = 0u;
      break;

    case MC_SL_FAULT:
    case MC_SL_IDLE:
    default:
      mc_sl_i_cmd = 0;
      break;
  }
#endif
}

/* Аппаратная авария по входу TIM1_BKIN (компаратор шунта). Вызывается из
   TIM1_BRK_IRQHandler. Ключ уже погашен железом (MOE сброшен аппаратурой),
   здесь фиксируем защёлку и приводим ПО в состояние «снято». */
static uint16_t hw_cnt = 0;

void mc_hw_trip(void)
{
  if (mc_cal_busy()) calx_trip_seen = 1u;   /* BKIN в прогоне валит калибровку */
  hw_cnt++;

  /* Аппаратная защита выключена командой HW0: срыв игнорируем — ключ уже
     погашен железом, возвращаем MOE. */
  if (!hw_enable)
  {
    __HAL_TIM_MOE_ENABLE(&htim1);
    return;
  }

  /* Ложный срыв: компаратор шунта сработал, когда тока в контуре почти
     нет (помеха на линии BKIN). Ключ уже погашен железом — возвращаем MOE
     и НЕ трогаем регулятор: иначе каждый такой «срыв» гасит выход, кнопка
     включает его снова, control_reset обнуляет рампу — и задание проваливается
     (записи 16.11, ht растёт). */
  if (mc_i_meas < 400)
  {
    __HAL_TIM_MOE_ENABLE(&htim1);
    return;
  }

  /* Не затираем уже активную программную аварию: если сначала сработал
     TRIP_PEAK/TRIP_THERMAL, а следом компаратор, в логе должен остаться
     первый (более информативный для подбора порогов) код. Аппаратный
     срыв пишется только когда аварий не было. */
  if (mc_trip == TRIP_NONE) { mc_trip = TRIP_HW; trip_time_ms = HAL_GetTick(); }
  mc_inverter_on = 0;
  mc_duty    = 0;
  ci_integral_fx = 0;
  sp_integral_fx = 0;
  mc_i_ref   = 0;
  i_ref_slew = 0;
  sp_want    = 0;
  sp_want_pid = 0;
  sp_ff      = 0;
  i_ff_slow  = 0;
  tq_ref_ramp = 0;
  soft_start  = 0;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0u);
}

/* ===== Сброс защёлки защиты (команда RS) =====
   Сбрасывает trip, тепловой интеграл и счётчики перегрузки.
   Без этого RS только снимал флаг, но thermal_integral оставался
   выше порога и защита срабатывала снова на следующем тике. */
void mc_trip_reset(void)
{
  /* Была ли защёлка на самом деле. RS на исправно работающем приводе не
     должен трогать контур: иначе одна команда даёт провал уставки до нуля.
     А вот после настоящей аварии выход был закрыт, ток физически нулевой,
     поэтому нулевой старт совпадает с реальностью и любая попытка «сохранить
     ток» сохраняла бы ноль. Различать тип аварии (OC / PEAK / THERMAL / HW)
     не нужно по той же причине: во всех случаях ток уже снят. */
  uint8_t had_trip = (mc_trip != TRIP_NONE) ? 1u : 0u;

  mc_trip = TRIP_NONE;
  /* SP1: неудачная попытка восстановления снимается вместе с RS. */
  sp1_retry_state      = SP1_RETRY_IDLE;
  sp1_retry_attempts   = 0u;
  sp1_retry_current_ok = 0u;
  sp1_retry_motion_us  = 0u;
  sp1_retry_motion_ms  = 0u;
  sp1_retry_edges_start = 0u;
  sp1_retry_reason     = 0u;
  sp1_stall_cond       = 0u;
  sp1_stall_ms         = 0u;
  sp1_stall_us         = 0u;
  thermal_integral = 0;
  oc_frames    = 0;
  peak_frames  = 0;   /* иначе недобитый счётчик сработает сразу */
  tq_hold_us   = 0;   /* сброс таймера стоянки под током */
  tq_ref_ramp  = 0;   /* момент вернётся плавно, а не рывком */
  if (had_trip)
  {
    /* Уставка внешнего контура, её slew-выход и среднее тока прямой связи —
       в ноль: после снятия защёлки контур обязан начать с нулевого тока, а не
       с того, что успел накопить до аварии. Ветка аварии в mc_task делает то
       же на каждом блоке, но полагаться на порядок обработки команды RS и
       блока АЦП нельзя — при неудачной последовательности уставка переживёт
       сброс. */
    sp_want     = 0;
    i_ref_slew  = 0;
    sp_want_pid = 0;
    sp_ff       = 0;
    i_ff_slow   = 0;
    duty_tract_sat = 0u;
  }
  trip_time_ms = HAL_GetTick();
  /* После аппаратной аварии (TIM1_BKIN) MOE сброшен железом —
     возвращаем его командой reset. Если источник аварии устранён,
     включение кнопкой поднимется нормально. */
  __HAL_TIM_MOE_ENABLE(&htim1);
}

/* ==========================================================================
 *  ОБРАБОТКА ПОЛОВИНЫ БУФЕРА АЦП
 * ========================================================================== */
/* --- Калибровка датчика напряжения ------------------------------------
   UZ      — запомнить ноль: мотор обесточен, на клеммах 0 В.
   US<мВ>  — при подаче известного напряжения (по мультиметру) пересчитать
             крутизну: сколько микровольт на отсчёт АЦП. Пример: US60300
             для 60.30 В.
   Обе величины сохраняются в Cfg_t (резерв под раскладку дисплея). */
void mc_u_zero(void)
{
  if (mc_inverter_on) return;      /* только на обесточенном моторе */
  u_off_cnt = FROM_FX(u_raw_ffx);
  u_cal_zero = 1u;
}

void mc_u_span(int32_t millivolts)
{
  if (mc_inverter_on) return;
  if (!u_cal_zero) return;    /* сначала UZ: без нуля крутизна считается от мусора */
  int32_t d = FROM_FX(u_raw_ffx) - u_off_cnt;
  if (millivolts > 0 && millivolts <= 400000 && d > 20)
  {
    u_gain_uv = (int32_t)(((int64_t)millivolts * 1000) / d);   /* мкВ на отсчёт */
    u_cal_gain = 1u;
  }
}

void mc_adc_half(void) { adc_seq++; if (half_ready || full_ready) adc_overrun++; half_ready = 1; }
void mc_adc_full(void) { adc_seq++; if (half_ready || full_ready) adc_overrun++; full_ready = 1; }

static float est_kphi(float i);   /* определена ниже; нужна проверке датчика */

/* --- Диагностика датчика напряжения ----------------------------------
   Раздельно копим P и N: d = N−P (дифференциальная часть) и cm = (P+N)/2
   (синфазная). Раз в секунду агрегаты уходят в телеметрию: средние, СКО,
   число скачков d между блоками и насыщений каналов. Только чтение уже
   готовых отсчётов — на контур не влияет. */
typedef struct
{
  uint32_t n;
  int64_t  sd, sd2;        /* суммы d и d^2   */
  int64_t  scm, scm2;      /* суммы cm и cm^2 */
  int32_t  d_lo, d_hi, cm_lo, cm_hi;
  int32_t  d_prev, cm_prev;
  uint32_t jumps, sat;
  uint32_t cm_jumps;       /* скачки синфазной части */
} u_diag_t;

static u_diag_t u_diag;
static uint32_t u_diag_n, u_diag_j, u_diag_s, u_diag_cj;   /* снимок для телеметрии */
static int32_t  u_diag_d, u_diag_ds, u_diag_c, u_diag_cs;

static uint32_t isqrt64(uint64_t v)
{
  uint64_t r = 0u, bit = 1ULL << 62;
  while (bit > v) bit >>= 2;
  while (bit)
  {
    if (v >= r + bit) { v -= r + bit; r = (r >> 1) + bit; }
    else              { r >>= 1; }
    bit >>= 2;
  }
  return (uint32_t)r;
}

/* Медиана пяти: копия, чтобы не портить кольцевой буфер. */
static int32_t median5_copy(const int32_t *src)
{
  int32_t a[5];
  int i, j;
  for (i = 0; i < 5; i++) a[i] = src[i];
  for (i = 0; i < 4; i++)
    for (j = i + 1; j < 5; j++)
      if (a[j] < a[i]) { int32_t t = a[i]; a[i] = a[j]; a[j] = t; }
  return a[2];
}

static int16_t fast_clamp(int32_t v)
{
  if (v > 32767)  return 32767;
  if (v < -32768) return -32768;
  return (int16_t)v;
}

/* Один отсчёт быстрого следа раз в FAST_DIV блоков. Вызывается из
   process_block, то есть в контексте АЦП: только запись в массив. */
static void fast_sample(void)
{
  /* След зафиксирован: не перезаписываем кольцо, пока панель не заберёт
     кадр. Предыдущие значения обновляем, чтобы после разморозки не
     сработал ложный триггер на «дырке» во времени. */
  if (fast_ready)
  {
    fast_prev_i = mc_i_meas;
    fast_prev_duty = mc_duty;
    return;
  }
  if (++fast_div < FAST_DIV) return;
  fast_div = 0u;

  int32_t i = mc_i_meas;
  int32_t duty = mc_duty;
  int16_t *s = fast_trace[fast_pos];

  /* Пять полей: скорость модели, энкодер, скважность, ток, уставка тока.
     Шаг 10 мс — окно 0.73 с: важнее длительность, чем минувшие 2.2 мс. */
  s[0] = fast_clamp(mc_rpm_meas);
  s[1] = fast_clamp(mc_rpm_enc);
  s[2] = fast_clamp(duty);
  s[3] = fast_clamp(i);
  s[4] = fast_clamp(mc_i_ref);
  fast_pos = (uint8_t)((fast_pos + 1u) % FAST_SLOTS);

  if (fast_fill)
  {
    if (--fast_fill == 0u) { fast_ready = 1u; fast_hold = 24u; fast_phase = 0u; fast_seq++; }
  }
  else if (mc_inverter_on && fast_cool == 0u)
  {
    int32_t ai = (i < 0) ? -i : i;
    int32_t ap = (fast_prev_i < 0) ? -fast_prev_i : fast_prev_i;

    /* Провал тока подтверждаем двумя отсчётами подряд (~4.4 мс): одиночная
       пульсация ШИМ не должна запускать след. Сброс скважности — тоже по
       двум отсчётам: в режиме P12 duty уходит в 0 на каждом периоде, и
       одиночный ноль иначе запускал бы след бесконечно. */
    if (ap > 500 && ai + 250 < ap)
    {
      if (fast_drop < 3u) fast_drop++;
    }
    else fast_drop = 0u;

    if (duty == 0)
    {
      if (fast_zero < 3u) fast_zero++;
    }
    else fast_zero = 0u;

    if (fast_drop >= 2u || (fast_prev_duty >= 50 && fast_zero >= 2u))
    {
      fast_trig = (uint8_t)((fast_pos + FAST_SLOTS - 1u) % FAST_SLOTS);
      fast_fill = FAST_POST;
      fast_drop = 0u;
      fast_zero = 0u;
    }
  }
  fast_prev_i = i;
  fast_prev_duty = duty;
}

static void process_block(const volatile uint16_t *buf)
{
  const uint32_t n = ADC_HALF_SETS;
  int64_t sum_sq = 0;
  int32_t dc = 0;
  uint32_t pot_sum = 0, cl_sum = 0;
  int32_t peak_raw = 0;
  int32_t u_sum = 0;
  int32_t u_min = 32767, u_max = -32768;
  uint32_t p_sum = 0, n_sum = 0;

  for (uint32_t k = 0; k < n; k++)
  {
    const uint32_t s = ADC_CH_N;
    int32_t d = (int32_t)buf[k * s + 0] - (int32_t)buf[k * s + 1];
    d -= i_offset;                       /* вычитаем калиброванный ноль */
    diff[k] = (int16_t)d;
    dc += d;
    sum_sq += (int64_t)d * d;
    pot_sum += buf[k * s + 2];
    cl_sum  += buf[k * s + 3];
    /* Дифференциальный выход датчика напряжения. На этой плате при «+» на
       входе делителя VOUTN выше VOUTP, поэтому берём N − P: тогда плюс на
       клеммах даёт положительное mc_u_dv. Перепаивать входы не нужно. */
    {
      int32_t ru = (int32_t)buf[k * s + 5] - (int32_t)buf[k * s + 4];
      u_sum += ru;
      p_sum += buf[k * s + 4];
      n_sum += buf[k * s + 5];
      if (ru < u_min) u_min = ru;
      if (ru > u_max) u_max = ru;
    }

    int32_t ad = (d < 0) ? -d : d;
    if (ad > peak_raw) peak_raw = ad;
  }

  dc /= (int32_t)n;
  mc_pot_raw = pot_sum / n;
  uint32_t cl_raw = cl_sum / n;

  /* --- Напряжение двигателя с AMC1311 --------------------------------
     Разность усреднена по блоку (≈8 периодов ШИМ 30 кГц), дальше лёгкий
     фильтр: RC на входе уже сглаживает, но фронты дают остаток. */
  mc_u_raw = u_sum / (int32_t)n;

  /* --- Раздельная статистика P и N за блок (диагностика) --------------- */
  {
    int32_t p_avg  = (int32_t)(p_sum / n);
    int32_t n_avg  = (int32_t)(n_sum / n);
    int32_t d_blk  = mc_u_raw;                 /* среднее N − P за блок */
    int32_t cm_blk = (p_avg + n_avg) / 2;      /* синфазная часть        */

    if (u_diag.n == 0u)
    {
      u_diag.d_lo = u_diag.d_hi = d_blk;
      u_diag.cm_lo = u_diag.cm_hi = cm_blk;
      u_diag.d_prev = d_blk;
      u_diag.cm_prev = cm_blk;
    }
    if (d_blk < u_diag.d_lo) u_diag.d_lo = d_blk;
    if (d_blk > u_diag.d_hi) u_diag.d_hi = d_blk;
    if (cm_blk < u_diag.cm_lo) u_diag.cm_lo = cm_blk;
    if (cm_blk > u_diag.cm_hi) u_diag.cm_hi = cm_blk;
    u_diag.sd  += d_blk;
    u_diag.sd2 += (int64_t)d_blk * d_blk;
    u_diag.scm  += cm_blk;
    u_diag.scm2 += (int64_t)cm_blk * cm_blk;
    {
      int32_t jd = d_blk - u_diag.d_prev;
      if (jd < 0) jd = -jd;
      if (jd > 30) u_diag.jumps++;   /* >4 В между соседними блоками */
      u_diag.d_prev = d_blk;
    }
    {
      /* Скачки синфазной части: по ним видно, дёргается ли общий потенциал
         (CMTI, земля) отдельно от дифференциальной помехи. */
      int32_t jc = cm_blk - u_diag.cm_prev;
      if (jc < 0) jc = -jc;
      if (jc > 30) u_diag.cm_jumps++;
      u_diag.cm_prev = cm_blk;
    }
    if (p_avg >= 4090 || p_avg <= 5 || n_avg >= 4090 || n_avg <= 5) u_diag.sat++;
    u_diag.n++;
  }
  /* Живость канала: у работающего АЦП размах внутри блока — единицы
     отсчётов шума (3–8). Залипший или отключённый вход даёт ровно ноль,
     а его du = 0 по диапазону неотличимо от настоящего 0 В на клеммах.
     Берём размах ИМЕННО этого блока: одиночная наводка от ШИМ не должна
     «оживлять» мёртвый вход на десятки блоков вперёд. */
  const int32_t u_spread_now = u_max - u_min;
  /* Фильтр в Q8: целочисленное /4 давало мёртвую зону в 4 отсчёта
     (0.5 В), а она понадобится при замере R на стоянке. Сдвиг знакового
     значения — неопределённое поведение в C, поэтому умножаем в
     расширенном типе. Сдвиг 2 (было 3): tau ≈ 1.1 мс вместо 2.2 мс —
     под быстрый вход 100 нФ. */
  u_raw_ffx += (int32_t)(((int64_t)mc_u_raw * (int64_t)(1 << FX) - u_raw_ffx) >> 2);
  {
    int32_t du  = FROM_FX(u_raw_ffx) - u_off_cnt;
    int32_t umv = (int32_t)(((int64_t)du * u_gain_uv) / 1000);   /* мВ */
    /* Округление к ближайшему, а не усечение к нулю: 0.1 В систематики
       критичны при замере R на стоянке. */
    mc_u_dv = (umv >= 0) ? (umv + 50) / 100 : (umv - 50) / 100;
    /* Битые gain/offset не должны родить невозможное напряжение. */
    if (mc_u_dv > 6000)  mc_u_dv = 6000;
    if (mc_u_dv < -6000) mc_u_dv = -6000;

    /* Достоверность. Границы ловят fail-safe (−2.5 В) и клиппинг. */
    uint8_t in_range = (du > -900 && du < 2600) ? 1u : 0u;

    /* На стоянке без тока на клеммах обязан быть нуль: окно по скважности
       там ничего не отсекает, и «плавающий» вход со смещением выглядит
       правдоподобно. Ловим его абсолютной проверкой. */
    if (mc_duty <= UV_DUTY_MIN &&
        mc_rpm_enc < 30 && mc_rpm_enc > -30 &&
        mc_rpm_meas < 30 && mc_rpm_meas > -30 &&
        mc_i_meas < 167 && mc_i_meas > -167)   /* ток < 0.2 А */
    {
      if (mc_u_dv > 150 || mc_u_dv < -150) in_range = 0u;   /* |U| < 1.5 В */
    }

    /* Если мотор крутится по энкодеру, а датчик показывает почти нуль —
       это обрыв или «плавающий» вход, а не 0 В на клеммах: на 100 об/мин
       ЭДС уже ~0.5–0.9 В. Без энкодера (SP1) проверить нечем. */
    if (mc_rpm_enc > 100 || mc_rpm_enc < -100)
    {
      if (mc_u_dv < 50 && mc_u_dv > -50) in_range = 0u;   /* |U| < 0.5 В */
    }

    /* Сглаживание для модели (медиана 5 + EMA 40 мс). Кормится только
       достоверными отсчётами: на отказе фильтр держит последнее значение,
       чтобы не тащить в модель fail-safe −2.5 В или клиппинг. */
    if (in_range)
    {
      u_last_ok_us = mc_us();   /* свежесть для детектора стопа */
      u_med_buf[u_med_pos] = mc_u_dv;
      u_med_pos = (uint8_t)((u_med_pos + 1u) % U_FLT_MED);
      int32_t m5 = median5_copy(u_med_buf);
      if (u_flt_init)
      {
        u_sens_flt_dv += (int32_t)(((int64_t)m5 - (int64_t)u_sens_flt_dv) *
                                   (int64_t)U_FLT_ALPHA >> 12);
      }
      else
      {
        int i;
        for (i = 0; i < 5; i++) u_med_buf[i] = m5;   /* заполнить буфер первым */
        u_med_pos = 0u;
        u_sens_flt_dv = m5;
        u_flt_init = 1u;
      }
    }

    /* Живость канала: размах АЦП. С входным RC 100 нФ (tau ≈ 1.9 мс)
       пульсации ШИМ 30 кГц на входе АЦП дают единицы-десятки отсчётов
       размаха, поэтому при активном ШИМ признак работает. Держим alive
       128 блоков (~35 мс), чтобы счётчик доверия не рвался на пропусках;
       мёртвый канал (размах 0) всё равно снимает доверие. */
    static uint16_t alive_hold = 0u;
    if (u_spread_now >= 2) alive_hold = 128u;
    else if (alive_hold)   alive_hold--;
    uint8_t alive = (alive_hold > 0u) ? 1u : 0u;
    /* EMA расчётного напряжения для окна правдоподобия. Объявлена здесь,
       чтобы сбрасываться при выключении инвертора (ниже), а не копить
       устаревшее значение через паузу. */
    static int32_t u_calc_f_dv = 0;
    static uint8_t u_calc_init = 0u;

    /* Физическое состояние входа до проверки согласия с моделью:
       именно оно (с живостью) идёт в телеметрию uok2, чтобы отказ датчика
       не путался с расхождением по модели. */
    const uint8_t sensor_range_ok = in_range;

    /* SP0: если энкодер жив, измеренное напряжение должно следовать за
       kФ·rpm + I·R. Ловит залипший вход на средних/высоких оборотах;
       ниже 400 модель сама неточна, поэтому там не применяем. */
    if (mc_rpm_enc > 400 || mc_rpm_enc < -400)
    {
      float ai = (float)((mc_i_meas < 0) ? -mc_i_meas : mc_i_meas) / (float)I_CNT_PER_A;
      if (ai > 0.3f)                     /* ниже — проверка недостоверна */
      {
        float u_exp = est_kphi(ai) * (float)mc_rpm_enc + ai * r_eff_ohm();
        /* Сравнение идёт в шкале модели (kФ/R), поэтому измеренное берём
           через тот же пересчёт UK. Иначе при UK≠1000 проверка видит
           расхождение ровно в UK раз и рвёт доверие живому датчику:
           по логу 12-04-40 uval был 1 только в 136 кадрах из 294. */
        float u_mea = (float)u_meas_scaled_dv() / 10.0f;
        float tol = ((u_exp < 0.0f) ? -u_exp : u_exp) * 0.5f + 0.5f;
        if (u_mea - u_exp > tol || u_exp - u_mea > tol) in_range = 0u;
      }
    }

    /* На выбеге (duty=0) сигнал постоянный, размах АЦП < 3 — это не мёртвый
       канал, а настоящая ЭДС. Если доверие уже взято, не теряем его из-за
       отсутствия пульсаций ШИМ; набор на малой скважности по-прежнему
       требует alive. */
    /* На стоянке и выбеге размах АЦП — плохой признак живости: ровный DC даёт
       0–2 отсчёта, и канал ложно объявлялся мёртвым (2.4 % кадров в прогоне
       08-45). Там живость определяется диапазоном и проверками выше (нулевое
       смещение на стоянке, «нуль при вращении» = обрыв). Размах оставляем
       признаком жизни только при активном ШИМ, где пульсации обязаны быть. */
    uint8_t live_ok = (mc_duty > UV_DUTY_PLAUS) ? alive : (sensor_range_ok ? 1u : 0u);
    /* u_trust_ok — прежний смысл: диапазон + живость + согласие с моделью;
       им пользуется детектор останова (u_fresh). */
    u_trust_ok = (in_range && live_ok) ? 1u : 0u;
    /* Состояние самого датчика — для телеметрии (uok2). Не зависит от
       калибровки и согласия с моделью, поэтому проверять датчик можно на
       стоянке. Доверие к модели (u_valid) по-прежнему требует in_range. */
    mc_u_ok = (sensor_range_ok && live_ok) ? 1u : 0u;

    /* Доверие не зависит от скважности: на малом ходу и выбеге напряжение
       клемм — это противо-ЭДС, и датчик там точнее расчёта duty·bus.
       Сбрасываем только при выключенном инверторе. Набираем доверие там,
       где расчёт вменяем (duty > 1.5 %), либо когда мотор уже крутится
       (>100 об/мин, ЭДС заведомо больше 0.5 В); на самой малой скважности
       с неподвижным валом не набираем — там плавающий вход неотличим
       от нуля. */
    if (!mc_inverter_on)
    {
      u_valid     = 0u;
      u_use_model = 0u;
      u_credit    = 0u;
      alive_hold  = 0u;
      u_calc_init = 0u;
    }
    else
    {
      uint8_t plaus_ok = 1u;
      if (mc_duty > UV_DUTY_PLAUS)     /* окно осмысленно с 1.5 % */
      {
        int32_t u_calc_dv = calc_u_dv(mc_duty, mc_i_meas);
        /* Сравниваем с EMA расчётного, а не с мгновенным: при пульсирующем
           токе mv скачет 3…30 В, и окно по мгновенному отсекает живой
           датчик. tau ≈ 16 блоков × 273 мкс ≈ 4.4 мс. */
        if (!u_calc_init) { u_calc_f_dv = u_calc_dv; u_calc_init = 1u; }
        else              { u_calc_f_dv += (u_calc_dv - u_calc_f_dv) / 16; }
        int32_t lo = u_calc_f_dv / 2;
        int32_t hi = u_calc_f_dv + u_calc_f_dv / 2 + 60;
        if (mc_u_dv < lo || mc_u_dv > hi) plaus_ok = 0u;
      }
      else if (u_valid == 0u &&
               mc_rpm_enc < 100 && mc_rpm_enc > -100 &&
               mc_rpm_meas < 100 && mc_rpm_meas > -100)
      {
        plaus_ok = 0u;   /* на малой скважности доверие не набираем */
      }

      /* Дренажный счётчик: одиночные сбои не рвут доверие, реальная потеря
         снимается за ~50 мс. Мёртвый/вне диапазона — быстрее (~6.5 мс). */
      /* На быстром изменении тока мгновенный отсчёт и медленный расчёт
         расходятся — окно правдоподобия рвёт доверие десятки раз за прогон
         (опыты 13.12). Пока ток меняется быстрее 0.25 А за блок, а также
         200 мс после такого броска, решение о доверии не обновляем:
         держим прежнее состояние. Это не расширяет допуски, а убирает
         ложные срабатывания на переходных. */
      static int32_t  u_pl_prev_i = 0;
      static uint32_t u_pl_hold_us = 0;
      int32_t u_di = mc_i_meas - u_pl_prev_i;
      if (u_di < 0) u_di = -u_di;
      u_pl_prev_i = mc_i_meas;
      if (u_di > (I_CNT_PER_A / 4)) u_pl_hold_us = mc_us();
      uint8_t u_hold = ((mc_us() - u_pl_hold_us) < 200000u) ? 1u : 0u;

      if (in_range && live_ok)
      {
        /* На переходном по току окно правдоподобия врёт — его не проверяем.
           Но живость и диапазон проверяются ВСЕГДА: реальный отказ датчика
           во время броска тока должен снимать доверие сразу, а не через
           200 мс. */
        if (!u_hold)
        {
          if (plaus_ok) { if (u_credit < U_CR_FULL) u_credit += U_CR_UP; }
          else          { u_credit = (u_credit > U_CR_DOWN) ? (u_credit - U_CR_DOWN) : 0u; }
        }
      }
      else
      {
        u_credit = (u_credit > U_CR_KILL) ? (u_credit - U_CR_KILL) : 0u;
      }
      if      (u_credit >= U_CR_IN)  u_valid = 1u;   /* вход */
      else if (u_credit <  U_CR_OUT) u_valid = 0u;   /* выход, гистерезис */
      /* Доверие считается ВСЕГДА, независимо от UO: оно нужно не только
         модели, но и потолку по U (UH) и индикации. UO влияет только на
         выбор источника для модели.

         Модель на датчике ВКЛЮЧЕНА (USENS_MODEL_FROM_SENSOR 1) — после
         перекалибровки AT 14.12: kФ в CAL снят против того же напряжения,
         что берёт модель (umv·UK), поэтому шкалы совпадают. Если датчик
         выпадет из доверия, модель вернётся к расчёту duty·UV·1.41 — он в
         1.4-1.6 раза выше реального, то есть оценка оборотов завысится,
         контур сбросит ток и обороты просядут. Разгона в эту сторону нет. */
      u_use_model = (USENS_MODEL_FROM_SENSOR && u_valid &&
                     !mc_u_force_calc && u_scale_pm) ? 1u : 0u;
    }
  }

  /* Фильтр тока в фикспойнте: без мёртвой зоны на малых значениях */
  i_filt_fx = lp_fx(i_filt_fx, dc, 1);
  mc_i_meas = FROM_FX(i_filt_fx);

  mc_rms_sq = (uint32_t)(sum_sq / (int64_t)n);
  /* Для тепловой модели: копим квадрат тока по блокам, чтобы I²R считался
     по среднему за интервал 100 мс, а не по одному случайному блоку. */
  th_i2_acc += mc_rms_sq;
  th_i2_n++;
  mc_peak = (uint32_t)peak_raw;

  /* --- Калибровка нуля датчика тока при duty=0 и выключенном инверторе.
         Раньше смещение диффпары не измерялось вообще, и весь ток был
         сдвинут на постоянную величину. --- */
  if (!mc_inverter_on && mc_duty == 0)
  {
    i_off_acc += dc + i_offset;          /* накапливаем СЫРОЕ значение */
    if (++i_off_n >= 64u)
    {
      int32_t off = i_off_acc / 64;
      /* Смещение диффпары на исправном датчике — единицы-десятки отсчётов.
         Сотни означают, что усилитель в упоре или шунт оборван: такой
         «ноль» запоминать нельзя, иначе весь ток поедет на эту величину
         и токовые защиты будут считать не то. */
      if (off > -300 && off < 300) { i_offset = off; i_off_done = 1; }
      else                         { i_off_done = 0; }
      i_off_acc = 0; i_off_n = 0;
    }
  }
  else { i_off_acc = 0; i_off_n = 0; }

  /* --- Устав PA3 (момент), с нижним ограничением cl_min_abs (абсолютный пол по току).
       cl_min_abs — отсчёты АЦП, не процент: иначе при смене CL пол разъезжается
       и душит двигатель. Если пол оказался выше предела — limit не подпускает
       распил, clamp работает корректно. */
  int32_t clv = (int32_t)((cl_raw * current_limit_set) / (ADC_FULL - 100));  /* край ручки PA3 не доходит до полной шкалы ~2,5 %: без поправки упор давал 2,35 вместо 2,4 А */
  /* В тяге с заданным TM ручка PA3 масштабируется на TM, а не на CL:
     иначе полный ход даёт ровно CL, и поднять выше CL нельзя. */
  int32_t tq_raw = clv;
  if (tq_mode && tq_imax)
    tq_raw = (int32_t)((cl_raw * (int32_t)tq_imax) / (ADC_FULL - 100));
  tq_pot_raw = (uint32_t)(tq_raw < 0 ? 0 : tq_raw);   /* до применения пола CN */
  int32_t cl_min = (int32_t)cl_min_abs;
  if (cl_min > (int32_t)current_limit_set) cl_min = current_limit_set;
  cl_from_pot = (uint32_t)clamp(clv, cl_min, current_limit_set);

  /* --- БЫСТРЫЙ ПИК: по мгновенному максимуму блока, не по среднему ---
     БЫЛО: срабатывание по одному отсчёту (peak_raw) — одиночная
     коммутационная иголка на шунте, невидимая в среднем токе, давала
     ложный TRIP_PEAK на холостом ходу. СТАЛО: 3 блока подряд —
     иголка отсекается, настоящее КЗ держится и ловится за единицы мс. */
  uint32_t peak_lim = current_limit_set * 2u;
  if (max_enable && mc_inverter_on && peak_raw >= (int32_t)peak_lim)
  {
    if (++peak_frames >= 10u) { trip_set(TRIP_PEAK); peak_frames = 0; }
  }
  else peak_frames = 0;

  fast_sample();   /* быстрый след срыва: раз в 8 блоков (~2.2 мс) */
}

/* ==========================================================================
 *  КОНТУР СКОРОСТИ + ЗАЩИТЫ (каждый SPEED_LOOP_DIV-й тик)
 * ========================================================================== */
/* Оценщик объявлен ниже — таблицы и подстройка живут рядом с телеметрией,
   но вызывается он уже из контура управления. */
static int32_t est_rpm(int32_t u, int32_t i_cnt);
static volatile int32_t est_z_rpm = 0;   /* сырая оценка модели для кросс-проверки */
static float est_dt_s = 0.004f;   /* шаг оценки, ставится из контура */
static void est_u_decay(void);    /* затухание U/I оценщика на выбеге */

/* Фильтры напряжения/тока оценщика. Объявлены здесь, а не у est_rpm,
   потому что нужны и в ветке выбега (затухание и bumpless-вход). */
static float est_u_f = 0.0f, est_i_f = 0.0f;

/* --- SP1: линейный выбег при срезе по перелёту -------------------------
   В срезе мост закрыт, ЭДС не измеряется, а экспоненциальное забывание
   (ED0/ED1) уводит оценку от реальной скорости: контур возвращает момент
   раньше времени и получает новый перелёт. Поэтому в срезе оценка убывает
   линейно со скоростью выбега D; D уточняется по энкодеру — он здесь
   только индикатор, в контур не входит. Ниже 300 об/мин — экспоненциальный
   пол с tau 2 с. */
static uint8_t  sp1_est_source = 0u;  /* 0 модель, 1 D, 2 D обучен, 3 пол, 4 энкодер, 5 ED */
static uint8_t  sp1_coast_active = 0u;
static uint16_t sp1_coast_d_rpm_s = SP1_COAST_D_DEFAULT;
static uint8_t  sp1_coast_d_adapted = 0u;
static uint32_t sp1_coast_sample_us = 0u;
static int32_t  sp1_coast_enc_prev = 0;
static uint32_t sp1_coast_edges_prev = 0u;
static uint32_t sp1_coast_frac = 0u;

static void sp1_coast_reset(void)
{
  sp1_coast_active = 0u;
  sp1_coast_sample_us = 0u;
  sp1_coast_frac = 0u;
}

static void sp1_coast_step(uint32_t dt_us)
{
  sp1_coast_active = 1u;
  uint32_t now_us = mc_us();
  if (sp1_coast_sample_us == 0u)
  {
    sp1_coast_sample_us = now_us;
    sp1_coast_enc_prev = mc_rpm_enc;
    sp1_coast_edges_prev = enc_good_total;
  }
  else if ((uint32_t)(now_us - sp1_coast_sample_us) >= SP1_COAST_WINDOW_US)
  {
    uint32_t elapsed = now_us - sp1_coast_sample_us;
    if (enc_ring_cnt >= 2u && enc_good_total != sp1_coast_edges_prev)
    {
      int64_t drpm = (int64_t)sp1_coast_enc_prev - (int64_t)mc_rpm_enc;
      int64_t d = (drpm * 1000000LL) / (int64_t)elapsed;
      if (d >= (int64_t)SP1_COAST_D_MIN && d <= (int64_t)SP1_COAST_D_MAX)
      {
        int32_t delta = (int32_t)d - (int32_t)sp1_coast_d_rpm_s;
        int32_t adj = delta / 4;
        if (adj == 0 && delta != 0) adj = (delta > 0) ? 1 : -1;
        sp1_coast_d_rpm_s = (uint16_t)((int32_t)sp1_coast_d_rpm_s + adj);
        sp1_coast_d_adapted = 1u;
      }
    }
    sp1_coast_sample_us = now_us;
    sp1_coast_enc_prev = mc_rpm_enc;
    sp1_coast_edges_prev = enc_good_total;
  }

  if (mc_rpm_est > SP1_COAST_FLOOR_RPM)
  {
    uint32_t n = (uint32_t)sp1_coast_d_rpm_s * dt_us + sp1_coast_frac;
    uint32_t dec = n / 1000000u;
    sp1_coast_frac = n % 1000000u;
    if (dec >= (uint32_t)(mc_rpm_est - SP1_COAST_FLOOR_RPM))
    { mc_rpm_est = SP1_COAST_FLOOR_RPM; sp1_coast_frac = 0u; }
    else mc_rpm_est -= (int32_t)dec;
    sp1_est_source = sp1_coast_d_adapted ? 2u : 1u;
  }
  else
  {
    uint32_t n = (uint32_t)mc_rpm_est * dt_us + sp1_coast_frac;
    uint32_t dec = n / SP1_COAST_FLOOR_TAU_US;
    sp1_coast_frac = n % SP1_COAST_FLOOR_TAU_US;
    mc_rpm_est = (mc_rpm_est > (int32_t)dec) ? mc_rpm_est - (int32_t)dec : 0;
    sp1_est_source = 3u;
  }
}


/* --- Кольцо трассировки контура (см. LoopTrace_t в mc.h) ---------------
   Пишется в конце speed_and_limits, то есть на 225 Гц. Пока идёт выгрузка,
   запись останавливается: иначе кольцо (0.57 с) успевает перезаписаться и
   в файл попали бы два разных отрезка времени вперемешку. */
static LoopTrace_t loop_trace[LOOP_TRACE_N];
static uint16_t     loop_trace_idx = 0u;   /* слот следующей записи */
static uint16_t     loop_trace_cnt = 0u;   /* сколько записано, 0..LOOP_TRACE_N */
volatile uint8_t    mc_trace_dump_req = 0u;

/* --- Режим триггера (команда TD1) ----------------------------------------
   Запись идёт постоянно, пока не сработал триггер по расхождению задания и
   энкодера. После срабатывания пишется ещё TRACE_POST_N отсчётов, и только
   потом кольцо замирает и уходит на выгрузку. Так в файл попадает и то, что
   было ДО события: пост-запись плюс остаток кольца — примерно 0.42 с истории
   до триггера и 0.15 с после (пост-запись меньше кольца, иначе предыстория
   вытесняется целиком).
   Снимок по TD0 (просто TD) работает как раньше: выгружается то, что уже
   лежит в кольце, без ожидания события. */
#define TRACE_TRIG_RPM  200      /* порог |задание − энкодер|, об/мин */
#define TRACE_POST_N    32u      /* пост-запись; остальные 96 записей — предыстория */
static uint8_t  trace_arm  = 0u;  /* 1 — ждём триггер */
static uint8_t  trace_trig = 0u;  /* 1 — сработал, идёт пост-запись */
static uint16_t trace_post = 0u;

/* Взвести трассу на событие (команда TD1). */
void mc_trace_arm(void)
{
  mc_trace_dump_req = 0u;
  trace_trig = 0u;
  trace_post = 0u;
  trace_arm  = 1u;
}

/* Требование к размеру структуры: 256 x 16 = 4 КБ RAM. Если поле
   добавят или тип поменяют — сборка упадёт здесь, а не на нехватке памяти. */
typedef char loop_trace_size_check[(sizeof(LoopTrace_t) == 16u) ? 1 : -1];

static void speed_and_limits(uint32_t dt_us)
{
#if (MC_SL_START_ENABLE && MC_SL_FORCE_MODEL)
  /* Экспериментальный режим без энкодера: источник скорости всегда модель,
     команды SP игнорируются. При MC_SL_FORCE_MODEL 0 режим задаётся как раньше. */
  spd_src = 1u;
#endif
  int32_t rpm_enc = enc_read_rpm();
  /* Оценка оборотов по модели: считается здесь, в контуре, а не в телеметрии.
     Раз в 8 тактов — сотни герц вместо десяти. Запаздывание падает на порядок,
     и регулятор успевает за просадкой, а не догоняет её «буграми» тока. */
  {
    static uint8_t est_div = 0;
    if (++est_div >= 1u)   /* каждый вызов контура: ~225 Гц вместо 28 */
    {
      est_div = 0u;
      /* Напряжение для модели: измеренное на клеммах, если датчик в
         рабочем диапазоне, иначе прежняя оценка по скважности и сети. */
      /* Bumpless transfer: при смене источника (расчёт ↔ измерение) не
         ступенька, а плавный переход за ~35 мс (8 вызовов контура на
         225 Гц). Это не смешивание: после перехода держится только новый
         источник, но west не прыгает. */
      static int32_t u_src_dv = 0;
      static uint8_t u_src_init = 0u;
      /* Источник напряжения для модели.
         UO1 — только формула (рабочий режим, проверен на стенде).
         UO0 — взвешенное слияние: датчик подмешивается только там, где он
         достоверен (скважность и ток выше мёртвой зоны), остальное — формула.
         Вес по скважности: 0 ниже 4 %, 1 выше 6 %; поправка по току: 0.2 при
         0.3 А и ниже, 1.0 при 1.2 А и выше (на малом токе при малой скважности
         датчик проваливается — проверено логом 14-30-45). */
      int32_t u_calc = calc_u_dv(mc_duty, mc_i_meas);
      int32_t u_target;
      {
        /* Последнее валидное измеренное напряжение: нужно, чтобы при потере
           датчика поправка уходила в ноль по уже известной величине, а не
           ступенькой (см. плавный вес ниже). */
        static int32_t u_sens_hold = 0;
        float w_t = 0.0f;
        if (u_use_model)
        {
          int32_t u_sens = u_meas_scaled_dv();
          if (u_sens > 0) u_sens_hold = u_sens;
          float duty_pct = (float)mc_duty / 10.0f;
          float amps     = (float)((mc_i_meas < 0) ? -mc_i_meas : mc_i_meas)
                           / (float)I_CNT_PER_A;
          /* Пороги подняты по опытам 13.12: на холостом ходу (7–9 % ШИМ)
             датчик в мёртвой зоне и шумит на 10–20 В, поэтому до 8 % его
             не мешаем вовсе; полный вес — с 12 % и 1.4 А. Базовой добавки
             0.2 больше нет: на малом токе датчик не нужен. */
          float qd = (duty_pct - 8.0f) / 4.0f;       /* 0 при 8 %, 1 при 12 % */
          float qi = (amps - 0.8f) / 0.6f;           /* 0 при 0.8 А, 1 при 1.4 А */
          if (qd < 0.0f) qd = 0.0f;
          if (qd > 1.0f) qd = 1.0f;
          if (qi < 0.0f) qi = 0.0f;
          if (qi > 1.0f) qi = 1.0f;
          w_t = qd * qi;
          if (u_sens <= 0) w_t = 0.0f;   /* нет валидного отсчёта — не подмешиваем */
        }
        /* Вес меняется плавно в ОБЕ стороны: при потере датчика или переходе
           на UO1 поправка уходит в ноль за ~25 мс, без ступеньки. Шаг от
           фактического периода контура, иначе при смене SL время меняется. */
        float dw = (est_dt_s > 0.0f) ? (est_dt_s / 0.025f) : 0.02f;
        if (dw > 1.0f) dw = 1.0f;
        float w = mc_w_sensor;
        if (w_t > w) { w += dw; if (w > w_t) w = w_t; }
        else         { w -= dw; if (w < w_t) w = w_t; }
        if (w < 0.0f) w = 0.0f;
        if (w > 1.0f) w = 1.0f;
        mc_w_sensor = w;
        u_target = u_calc + (int32_t)((float)(u_sens_hold - u_calc) * w);
      }
      if (!u_src_init) { u_src_dv = u_target; u_src_init = 1u; }
      else             { u_src_dv += (u_target - u_src_dv) / 4; }
      int32_t ue = u_src_dv;
      int32_t ie = (mc_i_meas < 0) ? -mc_i_meas : mc_i_meas;
      est_dt_s = (float)dt_us / 1000000.0f;
      /* Модель применима только в моторинге: U = I·R + kФ·ω. На выбеге
         (duty=0) напряжение — это ЭДС, а ток свободный/тормозной, знак
         другой; считать оттуда west нельзя. */
      uint8_t motoring = (mc_inverter_on && mc_duty > UV_DUTY_PLAUS &&
                          mc_i_ref > 0 && mc_i_meas > 0) ? 1u : 0u;
      if (motoring)
      {
        sp1_est_source = 0u;
        if (spd_src == 1u && sp1_coast_active)
        {
          est_u_f = (float)ue / 10.0f;
          est_i_f = (float)ie;
        }
        sp1_coast_reset();
        int32_t ne = est_rpm((int32_t)ue, ie);
        static uint32_t blind_us = 0;
        if (ne > 0)                          /* наблюдаемая оценка есть */
        {
          blind_us = 0u;
          int32_t d = ne - mc_rpm_est;
          if (d > 60) d = 60;
          if (d < -60) d = -60;
          mc_rpm_est += d;
        }
        else
        {
          /* Слепая зона (ЭДС < I·R). Держим последнюю оценку ~0.5 с, потом
             гасим tau≈2 с — иначе west обнуляется, хотя мотор крутится. */
          blind_us += dt_us;
          if (blind_us > 500000u)
          {
            int32_t dec = (int32_t)((float)mc_rpm_est * est_dt_s / 2.0f);
            if (dec < 1) dec = 1;          /* иначе залипает на 1–2 об/мин */
            mc_rpm_est = (mc_rpm_est > dec) ? (mc_rpm_est - dec) : 0;
          }
        }
      }
      else
      {
        /* Выбег/торможение: при живом энкодере берём его, иначе держим
           последнюю оценку и медленно гасим. Одиночный импульс не считаем
           «живым»: нужно хотя бы два периода в кольце, иначе west прыгает. */
        uint32_t ecnt;
        __disable_irq();
        ecnt = enc_ring_cnt;
        __enable_irq();
        int32_t w   = mc_rpm_est;
        int32_t lim = w / 4 + 100;      /* выбег плавный: скачок — это импульс */
        if (spd_src != 1u && rpm_enc != 0 && ecnt >= 2u &&
            rpm_enc - w <= lim && w - rpm_enc <= lim)
        {
          mc_rpm_est = rpm_enc;
          sp1_est_source = 4u;
          sp1_coast_reset();
        }
        else if (spd_src == 1u && mc_inverter_on && rpm_over_latch &&
                 mc_rpm_set >= MC_SP1_MIN_RPM && !ol_mode && !tq_mode)
        {
          /* Срез по перелёту: линейный выбег вместо забывания. */
          sp1_coast_step(dt_us);
        }
        else
        {
          /* ED1 — только при выключенном инверторе; при включённом мосте
             (вне среза) держим прежнее ED0, чтобы оценка не падала. */
          est_u_decay();   /* не даём старому U поднимать оценку импульсами duty */
          float tau_c = (mc_coast_fast &&
                         (spd_src != 1u || !mc_inverter_on)) ? 0.7f : 2.0f;
          int32_t dec = (int32_t)((float)mc_rpm_est * est_dt_s / tau_c);
          if (dec < 1) dec = 1;
          mc_rpm_est = (mc_rpm_est > dec) ? (mc_rpm_est - dec) : 0;
          sp1_est_source = 5u;
          sp1_coast_reset();
        }
      }
      if (mc_rpm_est < 0) mc_rpm_est = 0;
    }
  }
  /* --- Q3: кросс-проверка модели. Только SP2 (гибрид): в SP1 энкодер
     не должен влиять на модель вообще. Коррекция мягкая, флаг model_bad
     виден в телеметрии. ------------------------------------------------ */
  if (spd_src != 2u)
  {
    eq_override = 0u;
  }
  else
  {
    static uint16_t eq_bad = 0u;
    static uint8_t  model_bad = 0u;
    int32_t ref = 0;
    if (mc_rpm_enc > 100 || mc_rpm_enc < -100)
      ref = mc_rpm_enc;
    else if (u_valid && mc_duty > UV_DUTY_PLAUS && mc_i_meas > 200)
    {
      float ia = (float)mc_i_meas / (float)I_CNT_PER_A;
      float kf = est_kphi(ia);
      if (kf > 1e-4f)
        ref = (int32_t)(((float)(u_meas_scaled_dv() / 10) - r_eff_ohm() * ia) / kf);
    }
    if (!mc_inverter_on || ref <= 100)
    {
      eq_bad = 0u;
      model_bad = 0u;
    }
    else
    {
      int32_t d = est_z_rpm - ref;
      if (d < 0) d = -d;
      if ((int32_t)d * 100 > ref * 25 && mc_i_ref > 100)
      { if (eq_bad < 60000u) eq_bad += 4u; }
      else if (eq_bad > 0u) eq_bad--;          /* плавный сброс, не в 0 */
      model_bad = (eq_bad > 500u) ? 1u : 0u;
      if (model_bad) mc_rpm_est += (ref - mc_rpm_est) / 4;
    }
    eq_override = model_bad;
  }
  /* --- Источник скорости: SP1 — чистая модель, SP2 — гибрид ------------
     SP1: энкодер в контуре не участвует; SP2: 500/450 и проверка
     правдоподобности модели. */
  static int32_t rpm_enc_fx = 0;
  static uint8_t src_prev = 0u;
  static uint8_t src2     = 0u;
  int32_t rpm = rpm_enc;
  uint8_t src = 0u;
  {
    int32_t ea = (rpm_enc < 0) ? -rpm_enc : rpm_enc;
    if (spd_src == 1u)
      /* SP1 — ЧИСТАЯ модель: энкодер в контуре не участвует ни на каких
         оборотах. Низы могут дёргаться — это цена бездатчикового режима;
         для пуска/низов есть SP2 (гибрид). */
      src = 1u;
    else if (spd_src == 2u)
    {
      if      (ea > 500)              src2 = 1u;
      else if (ea != 0 && ea < 450)   src2 = 0u;
      if (ea == 0 && mc_i_meas > 400) src2 = 1u;
      src = src2;
    }
    /* Гейт правдоподобности — только для SP2: в SP1 энкодера нет. */
    if (spd_src == 2u && src == 1u && ea > 150 &&
        mc_rpm_est < (ea * 7) / 10) src = 0u;
  }
  if (src != src_prev) mc_speed_ref_reset();
  src_prev = src;
  rpm = src ? mc_rpm_est : rpm_enc;
  spd_act = src;
  /* На низких оборотах данные и так редкие — дополнительное сглаживание
     только добавляет запаздывание. Ниже 500 об/мин фильтруем слабее. */
  uint32_t fsh = rpm_filt_shift >= 1u ? rpm_filt_shift : 1u;
  /* Цепочка энкодера живёт своим сдвигом: она эталон для автоподстройки
     kФ и источник для защит, и «модельное» досглаживание ей не нужно.
     Раньше fsh += 2 применялся к обеим цепочкам, и в бездатчиковом режиме
     mc_rpm_enc получал лишние ~70 мс запаздывания: окно стабильности от
     этого проходило легче, а est_scale сходился к запаздывающему эталону. */
  uint32_t fsh_enc = fsh;
  /* Модельный контур: оценка сама шумит на сотню оборотов. С энкодерными
     коэффициентами ПИД это давало автоколебания (запись 28.11: ±300 об/мин,
     ток ±0,35 А). Фильтруем сильнее — теряем в быстроте, зато убираем
     раскачку. Только для контурного измерения, не для эталона. */
  if (src) fsh += 2u;
  if (rpm < 500 && fsh > 1u) fsh = 1u;
  if (rpm_enc < 500 && fsh_enc > 1u) fsh_enc = 1u;
  rpm_filt_fx = lp_fx(rpm_filt_fx, rpm, (int32_t)fsh);
  mc_rpm_meas = FROM_FX(rpm_filt_fx);
  /* Независимая цепочка от энкодера: защиты и автоподстройка пользуются ею,
     даже когда контур считает по модели. */
  rpm_enc_fx = lp_fx(rpm_enc_fx, rpm_enc, (int32_t)fsh_enc);
  mc_rpm_enc = FROM_FX(rpm_enc_fx);
  if (mc_rpm_enc < 0) mc_rpm_enc = 0;

  /* --- Сброс памяти контура по команде SP (см. mc_speed_ref_reset) -------
     Делается здесь, когда новое измерение уже посчитано и spd_act известен.
     История D инициализируется ТЕКУЩЕЙ ошибкой, а не нулём: иначе фильтр D
     на первом такте выдал бы скачок на долю свежей ошибки, которой физически
     не было. Среднее тока прямой связи берётся с фактического тока — при
     обнулении в ноль первая же добавка (i − 0)/3 дала бы ложный импульс при
     неизменившемся токе. Уставку тока не обнуляем: продолжаем с текущего
     i_ref_slew, чтобы вал не получил провал момента. */
  if (sp_ref_reset_req)
  {
    sp_ref_reset_req = 0u;
    /* Безступенчатый переход: сразу заводим интегратор на текущую уставку
       тока. Иначе при малом Ki в модельном режиме P-составляющая не удержит
       вал, ток провалится ниже EST_I_MIN и оценка обнулится. Коэффициент
       берём с учётом модельного масштаба: gains_update() вызывается ниже. */
    {
      int32_t ki_seed = FROM_FX(ki_base_fx);
      if (spd_act)
        ki_seed = (int32_t)(((int64_t)ki_seed * mc_model_ki_pm) / 1000);
      if (ki_seed > 0)
      {
        sp_integral_fx = (int32_t)(((int64_t)i_ref_slew * 100000000LL) /
                                   ((int64_t)ki_seed * (int64_t)I_CNT_PER_A));
        {
          int64_t l = ((int64_t)current_limit * 100000000LL) /
                      ((int64_t)ki_seed * (int64_t)I_CNT_PER_A);
          if (l < 2000000LL) l = 2000000LL;
          if (l > 20000000LL) l = 20000000LL;
          sp_integral_fx = clamp(sp_integral_fx, -(int32_t)l, (int32_t)l);
        }
      }
      else
      {
        sp_integral_fx = 0;
      }
    }
    int32_t e0 = clamp(speed_err_dz(mc_rpm_set, mc_rpm_meas),
                       -SPEED_ERR_CLAMP, SPEED_ERR_CLAMP);
    sp_err_filt_fx = TO_FX(e0);
    sp_err_prev_fx = TO_FX(e0);
    i_ff_slow = mc_i_meas;
    sp_ff = 0;
    sp_want_pid = i_ref_slew;
    sp_want     = i_ref_slew;
  }

  /* По УСТАВКЕ, а не по измеренным оборотам: при набросе нагрузки вал
     просаживается, и выбор зоны по факту снижал Kp именно тогда, когда
     нужно вытаскивать обороты обратно (положительная обратная связь). */
  gains_update(mc_rpm_set);

  /* --- Действующий порог тока ------------------------------------------ */
  uint32_t now = HAL_GetTick();
  uint32_t lim;
  if (tq_mode)
  {
    lim = tq_imax ? tq_imax : current_limit_set;
  }
  else if (torque_limit)
  {
    if (mc_inverter_on && (now - on_tick) < START_LIMIT_TIME_MS)
      lim = current_limit_set;                /* окно пуска — полный момент */
    else
      lim = cl_from_pot;
  }
  else lim = current_limit_set;               /* TL0 — настройка из CL */

  /* Наброс нагрузки: пускаем ток до 1.6 длительного предела не дольше
     boost_time_ms (BT). Тепловая модель I^2t это учтёт — она уже есть.
     Только в режиме оборотов: в тяге предел задаёт TM, его не трогаем.
     Гистерезис: между форсажами пауза 1 с, иначе ток дёргается
     и I^2t копится до срыва.
     Форсаж включается ТОЛЬКО если мотор реально потребляет ток близко
     к пределу: на пустых качелях оборотов ошибка большая, а ток мал —
     подливать нечего, форсаж добавил бы раскачку. */
  int32_t err_abs = mc_rpm_set - mc_rpm_meas;
  if (boost_rest > 0)                      /* отдых после форсажа */
  {
    boost_rest = (boost_rest > dt_us) ? boost_rest - dt_us : 0;
  }
  else if (boost_time_ms > 0 && !tq_mode && err_abs > mc_rpm_set / 4 &&
           mc_i_meas > (int32_t)(lim * 7 / 10))
  {
    boost_us += dt_us;
    if (boost_us < boost_time_ms * 1000u) lim = (lim * 16u) / 10u;
    else { boost_us = 0; boost_rest = 1000000u; }   /* 1 с остыть */
  }
  else if (err_abs < mc_rpm_set / 10) boost_us = 0;

#if MC_SL_START_ENABLE
  /* На пуске ток ограничен пусковым значением: момент не нужен, нужно
     стронуть вал и дождаться противо-ЭДС. Форсаж здесь тоже не помогает. */
  if (mc_sl_start_active())
  {
    uint32_t sl_lim = (uint32_t)MC_SL_I_MAX;
    if (sl_lim > current_limit_set) sl_lim = current_limit_set;
    if (lim > sl_lim) lim = sl_lim;
  }
#endif

  current_limit = lim;

  /* --- Защита от разгона и от обрыва энкодера ---------------------------
     enc_fault_us сбрасывается ниже при живом rpm (rpm >= 10). Окно выросло
     до 3 с: при отрисовке дисплея цикл может подтормаживать, и устаревший
     ноль rpm не должен читаться как обрыв датчика. */
  /* Защиты берут энкодер, пока он даёт ненулевые обороты; если он молчит —
     выбранный источник (модель). Так сторож остаётся независимым от контура. */
  /* В SP1 защиты не должны зависеть от энкодера: он физически читается,
     но в контур/защиты не входит. Иначе шум датчика даёт ложный OVERSPEED. */
  int32_t rpm_prot = (spd_src == 1u) ? mc_rpm_meas
                   : ((mc_rpm_enc != 0) ? mc_rpm_enc : mc_rpm_meas);

  if (rpm_prot > (RPM_MAX + RPM_MAX / 5))
    trip_set(TRIP_OVERSPEED);

  /* Обрыв датчика: ШИМ есть, отклика нет. Но если при этом ток ВЫСОКИЙ —
     вал реально стоит (заклинило, перегруз), и это не датчик: для такого
     есть TRIP_ARM. Иначе медленный набор тока на неподвижном валу через
     3 с давал ложный TRIP_ENC на исправном энкодере. */
  if (spd_src == 0u && !ol_mode && !tq_mode && mc_inverter_on && !soft_start &&
      mc_duty > (uint32_t)(PWM_MAX / 5) && mc_rpm_enc < 10 &&
      mc_i_meas < (int32_t)(current_limit / 2))
  {
    if (enc_fault_us == 0) enc_fault_us = now;
    else if ((now - enc_fault_us) > ENC_FAULT_MS) trip_set(TRIP_ENC);
  }
  else enc_fault_us = 0;

  /* --- Залипание датчика: заполнение под потолком, а обороты не растут.
        Было: антизалипание кольца не давало разгону перезаполнить буфер
        периодов, rpm залипал (в логе — 307 при росте duty вдвое), регулятор
        честно отрабатывал враньё и гнал мотор вразнос. Если после исправления
        кольца rpm снова встанет колом при высоком заполнении — это уже не
        антизалипание, а реальный обрыв/дребезг датчика, и лучше остановиться
        по защите, чем жечь мотор. */
  {
    static int32_t  rpm_prev = 0;
    static uint32_t stuck_us = 0;
    if (spd_src == 0u && !ol_mode && !tq_mode && mc_inverter_on && mc_duty > (uint32_t)(PWM_MAX * 3 / 4))
    {
      int32_t d = mc_rpm_enc - rpm_prev;
      if (d < 0) d = -d;
      /* Порог 5, а не точное равенство: на низких оборотах фильтрованный
         rpm подолгу стоит на одном числе из-за грубости 60 PPR. */
      if (d < 5)
      {
        if (stuck_us == 0) stuck_us = now;
        else if ((now - stuck_us) > 1500000u) trip_set(TRIP_ENC);
      }
      else { stuck_us = 0; rpm_prev = mc_rpm_enc; }
    }
    else { stuck_us = 0; rpm_prev = mc_rpm_enc; }
  }

  /* --- SP1: потеря наблюдаемости модели ---------------------------------
     Модель ослепла (west≈0), контур держит скважность у потолка SP1 и ток
     у предела — при этом вал может вращаться. OVERSPEED в SP1 смотрит на
     модель и такое не поймает. Энкодер здесь только индикатор, в контур
     не входит; при его отсутствии всё равно лучше стоп, чем разнос.
     Порог duty привязан к DL SP1 (15 %), а не к 3/4 PWM_MAX: иначе условие
     никогда не выполнится. */
  {
      static uint32_t mdl_lost_ms = 0;
      /* Порог привязан к тому же потолку, что действует сейчас: 25 %, пока
         датчик напряжения в доверии, иначе 15 %. Иначе при 25 % условие
         срабатывало бы на нормальной нагрузке (13.5–22 % скважности). */
      uint32_t cap_pct = (u_valid && u_hi_dv > 0)
        ? (uint32_t)SP1_DUTY_LIM_SENS : (uint32_t)SP1_DUTY_LIM_PCT;
      uint32_t sp1_dl = (uint32_t)((PWM_MAX * cap_pct) / 100);
      if (spd_src == 1u && !ol_mode && !tq_mode && mc_inverter_on && !soft_start &&
          mc_duty > (sp1_dl * 8u) / 10u &&
          mc_rpm_meas < 50 &&
          mc_i_meas > (int32_t)(current_limit * 3 / 4))
      {
        if (mdl_lost_ms == 0) mdl_lost_ms = now;
        else if ((now - mdl_lost_ms) > 2000u) trip_set(TRIP_ISENS);
      }
      else mdl_lost_ms = 0;
  }

  /* --- Достоверность датчика тока ------------------------------------------
     Есть заметный ШИМ — ток ОБЯЗАН быть. Нулевой ток при работающем
     двигателе означает обрыв шунта или усилителя, а не лёгкую нагрузку.
     Без этой проверки обрыв датчика молча снимает ВСЕ токовые защиты
     (OC, I2t, PEAK), а контур тока видит «тока нет» и открывает ключ
     до упора.
     Порог и выдержка взяты с запасом: 0.05 А заведомо ниже тока холостого
     хода любого якоря под ШИМ, 0.5 с длиннее переходного процесса. */
  {
    static uint32_t i_dead_us = 0;
    const int32_t I_MIN_OK = I_CNT_PER_A / 20;   /* 0.05 А в отсчётах */

    if (mc_inverter_on && !ol_mode &&
        mc_duty > (uint32_t)(PWM_MAX / 5) &&
        mc_i_meas < I_MIN_OK && mc_rms < (uint32_t)I_MIN_OK)
    {
      if (i_dead_us == 0) i_dead_us = now;
      else if ((now - i_dead_us) > 500000u)
      {
        /* Ток ноль и вал стоит — это обрыв ЯКОРЯ, а не датчика.
           Различаем, чтобы диагностика не врала. */
        if (mc_rpm_meas < 10) trip_set(TRIP_ARM);
        else                  trip_set(TRIP_ISENS);
      }
    }
    else i_dead_us = 0;

    /* Калибровка нуля не прошла: смещение неизвестно, значит неизвестен
       и ток. Работать с неизвестным током нельзя.
       Даём калибровке успеть набрать 64 блока после подачи питания:
       иначе пуск сразу после включения даёт ложный ISEN. */
    if (mc_inverter_on && !ol_mode && !i_off_done && HAL_GetTick() > 2000u)
      trip_set(TRIP_ISENS);
  }

  /* --- Потеря связи с ПК: управление идёт с ПК — обязаны видеть ПК ---
     Таймаут 5 с при пинге раз в секунду: пять пропущенных подряд
     считаются обрывом. Запас от случайной задержки USB. */
  if (rpm_virt_sw && mc_inverter_on && last_cmd_ms &&
      (HAL_GetTick() - last_cmd_ms) > 8000u)
  {
    trip_set(TRIP_COMM);
  }

  /* --- I^2t: тепловая модель. ТЕПЕРЬ С ЗАЩЁЛКОЙ.
         Порог масштабируется под действующий current_limit, иначе при
         поднятии лимита защита срабатывала бы намного позже (квадрат
         тока). current_limit учитывает и ручку PA3, и окно пуска. --- */
  if (thermal_enable)
  {
    int32_t ie = mc_i_meas - (int32_t)current_limit;
    if (ie > 0) thermal_integral += (uint32_t)(ie * ie) / 640u;
    else if (thermal_integral > 0) thermal_integral -= thermal_integral / 2560u;

    uint32_t th_max = (uint32_t)(((uint64_t)THERMAL_MAX_LIMIT
                       * current_limit * current_limit)
                       / ((uint64_t)CURRENT_LIMIT * CURRENT_LIMIT));
    if (th_max > 0u)
    {
      uint32_t p = (uint32_t)(((uint64_t)thermal_integral * 1000u) / th_max);
      mc_thi_pm = (p > 1000u) ? 1000u : p;
    }
    else mc_thi_pm = 0u;
    if (thermal_integral > th_max)
      trip_set(TRIP_THERMAL);
  }
  else { thermal_integral = 0; mc_thi_pm = 0u; }

  /* --- Режим 0/1: длительная перегрузка с авторестартом ----------------- */
  if (mc_inverter_on && !tq_mode && mc_trip == TRIP_NONE &&
      (current_prot_mode == 0 || current_prot_mode == 1))
  {
    /* Считаем по тикам контура скорости (~4.5 мс при блоке 0.28 мс и
       SL=16): 250 тиков это ~1.1 с, 1500 — ~6.7 с непрерывного
       превышения. Окно в 60 тиков (0.27 с) рубило бы на каждой работе
       «на пороге», которую TL как раз и задаёт. */
    uint32_t need = (current_prot_mode == 0) ? 250u : 1500u;
    /* «Ограничение момента» (TL) держит ток НА пороге — это штатный
       режим, а не авария. Трип только при выходе за 1.5 действующего
       порога (порог уже учитывает форсаж и CL от ручки). */
    uint32_t lim_oc = current_limit;
    if (torque_limit) lim_oc = (lim_oc * 3u) / 2u;
    if (mc_i_meas >= (int32_t)lim_oc)
    {
      if (++oc_frames > need) trip_set(TRIP_OC);
    }
    else oc_frames = 0;
  }

  /* --- Рампа уставки: строго раз в 40 мс, чтобы RU/RD/SS сохранили смысл */
  /* Границы сузили на ходу — подтягиваем уставку под новый потолок.
     Через рампу, а не рывком: мгновенное изменение уставки даёт удар
     тока и просадку, а RD для этого и существует. */
  if (rpm_virt_sw) {
    if (rpm_virt > rpm_hi) rpm_virt = rpm_hi;
    if (rpm_virt < rpm_lo) rpm_virt = rpm_lo;
  }
  if ((mc_us() - ramp_last_us) >= RAMP_PERIOD_US)
  {
    ramp_last_us = mc_us();

    rpm_target = rpm_virt_sw ? (int32_t)rpm_virt
                 : (int32_t)(rpm_lo + ((mc_pot_raw * (rpm_hi - rpm_lo)) / (ADC_FULL - 80)));  /* ручка оборотов доходит до 4015 отсчётов, а не до 4095: иначе верх задания недодаёт ~2 % */
    /* Край ручки даёт до 4095 отсчётов при делении на 4015 — задание может
       выйти за rpm_hi примерно на 2 %. Ограничиваем сразу: рампа в следующем
       такте клампится, а согласование в передаче автомата — нет, и уставка
       могла бы оказаться выше потолка. */
    rpm_target = clamp(rpm_target, (int32_t)rpm_lo, (int32_t)rpm_hi);
    sp1_hunt_req_rpm = rpm_target;   /* задание оператора до подмены */

    /* SP1 — чистая модель: ниже 400 об/мин она слепа и дёрганая.
       Ноль не трогаем — стоп по ручке должен работать. */
    if (spd_src == 1u && rpm_target > 0 &&
        rpm_target < (int32_t)MC_SP1_MIN_RPM)
      rpm_target = (int32_t)MC_SP1_MIN_RPM;

    /* Автомат восстановления подменяет только цель рампы, не задание. */
    uint32_t hunt_down = ramp_step_down;
    if (sp1_hunt_state == SP1_HUNT_DECEL ||
        sp1_hunt_state == SP1_HUNT_WAIT_STOP ||
        sp1_hunt_state == SP1_HUNT_LOCKOUT)
    {
      rpm_target = 0;
      hunt_down = SP1_HUNT_RAMP_DOWN_STEP;
    }

    if (rpm_ramp + (int32_t)ramp_step_up < rpm_target)
      rpm_ramp += (int32_t)ramp_step_up;
    else if (rpm_ramp > rpm_target + (int32_t)hunt_down)
      rpm_ramp -= (int32_t)hunt_down;
    else
      rpm_ramp = rpm_target;
    rpm_ramp = clamp(rpm_ramp, 0, (int32_t)rpm_hi);

    if (mc_inverter_on && soft_start < (uint32_t)PWM_MAX)
      soft_start += ss_step;
  }
  mc_rpm_set = mc_inverter_on ? rpm_ramp : rpm_target;

  /* --- SP1: детектор «тихого» стола ------------------------------------
     Контур снял ток (west > set → iref=0 → duty=0), а модель продолжает
     «ехать». Энкодер (только индикатор, не обратная связь) и/или
     измеренное напряжение на закрытом мосте показывают, что вал стоит.
     Сбрасываем устаревшую оценку и фильтр, взводим подхват: контур
     увидит ошибку и снова подаст ток. Если вал заклинен — ток потечёт,
     сработают I²t/OC. SP0/SP2 не затрагиваются. */
  uint8_t hunt_busy = (sp1_hunt_state == SP1_HUNT_DETECT ||
                       sp1_hunt_state == SP1_HUNT_DECEL ||
                       sp1_hunt_state == SP1_HUNT_WAIT_STOP ||
                       sp1_hunt_state == SP1_HUNT_RESTART ||
                       sp1_hunt_state == SP1_HUNT_LOCKOUT);

  if (spd_src != 1u || hunt_busy)
  {
    /* Бит 0 — детектор выключен: не SP1 или идёт цикл автомата. */
    sp1_stall_block = (1u << 0);
    sp1_stall_cond  = 0u;
    sp1_stall_ms    = 0u;
    sp1_stall_us    = 0u;
    if (sp1_retry_state == SP1_RETRY_ACTIVE)
    {
      sp1_retry_state      = SP1_RETRY_IDLE;
      sp1_retry_attempts   = 0u;
      sp1_retry_current_ok = 0u;
      sp1_retry_motion_us  = 0u;
      sp1_retry_motion_ms  = 0u;
      sp1_retry_edges_start = 0u;
      sp1_retry_reason     = 0u;
    }
  }
  else
  {
    uint32_t now_us = mc_us();
    int32_t enc_abs = (mc_rpm_enc < 0) ? -mc_rpm_enc : mc_rpm_enc;
    int32_t i_abs   = (mc_i_meas  < 0) ? -mc_i_meas  : mc_i_meas;

    /* Короткий EMA сырого датчика (~9 мс на такте контура) — только для
       veto движения. Медиана+EMA 40 мс слишком инерционна для этого. */
    if (u_emf_fast_init) u_emf_fast_dv += ((int32_t)mc_u_dv - u_emf_fast_dv) / 3;
    else { u_emf_fast_dv = mc_u_dv; u_emf_fast_init = 1u; }

    int32_t uf_abs = (u_sens_flt_dv < 0) ? -u_sens_flt_dv : u_sens_flt_dv;
    int32_t ua_abs = (u_emf_fast_dv < 0) ? -u_emf_fast_dv : u_emf_fast_dv;

    /* Достоверность: датчик в доверии и последний достоверный блок не старше
       50 мс. Устаревшее/недостоверное — «неизвестно», не «стоп». */
    uint8_t u_fresh = (u_trust_ok && (now_us - u_last_ok_us) < 50000u) ? 1u : 0u;

    /* Свежесть энкодера: время с последнего нового принятого периода. */
    if (enc_good_total != sp1_enc_prev_total)
    { sp1_enc_prev_total = enc_good_total; sp1_enc_prev_us = now_us; }
    uint8_t enc_stall = (enc_ring_cnt >= 2u && enc_abs < SP1_STALL_ENC_RPM &&
                         (now_us - sp1_enc_prev_us) > 200000u) ? 1u : 0u;

    uint8_t emf_stall  = (u_fresh && uf_abs < SP1_STALL_EMF_DV) ? 1u : 0u;
    uint8_t emf_moving = (u_fresh && ua_abs > SP1_STALL_VETO_DV) ? 1u : 0u;

    /* Ток выше порога дольше 30 мс — только тогда блокирует подтверждение. */
    if (i_abs >= (int32_t)SP1_STALL_I_CNT)
    { if (sp1_i_over_us == 0u) sp1_i_over_us = now_us; }
    else sp1_i_over_us = 0u;
    uint8_t i_block = (sp1_i_over_us && (now_us - sp1_i_over_us) > 30000u) ? 1u : 0u;

    uint8_t cancel = (!mc_inverter_on || ol_mode || tq_mode ||
                      mc_pot_raw < 50u || mc_trip != TRIP_NONE) ? 1u : 0u;
    uint16_t blk = 0u;

    sp1_dbg_ue  = u_emf_fast_dv;
    sp1_dbg_uev = u_fresh;
    sp1_dbg_efr = (now_us - sp1_enc_prev_us) / 1000u;
    sp1_dbg_iov = sp1_i_over_us ? (now_us - sp1_i_over_us) / 1000u : 0u;
    int32_t kick_i = (int32_t)((current_limit * SP1_RETRY_I_NUM) / SP1_RETRY_I_DEN);

    if (cancel && sp1_retry_state == SP1_RETRY_ACTIVE)
    {
      sp1_retry_state      = SP1_RETRY_IDLE;
      sp1_retry_attempts   = 0u;
      sp1_retry_current_ok = 0u;
      sp1_retry_motion_us  = 0u;
      sp1_retry_motion_ms  = 0u;
      sp1_retry_edges_start = 0u;
      sp1_retry_reason     = 5u;
    }

    if (sp1_retry_state == SP1_RETRY_FAILED)
    {
      /* Ждём RS: попытка уже была, выход заперт аварией. */
      sp1_stall_cond = 0u;
      sp1_stall_ms   = 0u;
    }
    else if (sp1_retry_state == SP1_RETRY_ACTIVE)
    {
      now_us = mc_us();

      /* Пока идёт попытка, модель не должна снова «увидеть» обороты. */
      mc_rpm_est  = 0;
      rpm_filt_fx = 0;
      mc_rpm_meas = 0;

      sp1_stall_block = 0u;
      sp1_stall_cond  = 1u;
      if (!sp1_retry_current_ok && i_abs > (kick_i * 2 / 3))
      {
        sp1_retry_current_ok = 1u;
        sp1_retry_current_us = now_us;
      }
      sp1_stall_ms = (sp1_retry_current_ok ?
                      (now_us - sp1_retry_current_us) :
                      (now_us - sp1_retry_start_us)) / 1000u;

      /* Успех — только по энкодеру: во время подачи тока umv — это ШИМ,
         а не ЭДС. Нужны не три случайных отсчёта, а устойчивое движение:
         выше 60 об/мин не менее 150 мс и несколько НОВЫХ принятых
         периодов энкодера. Иначе короткий всплеск от импульса тока
         закрывает попытку, а вал остаётся стоять. */
      uint32_t edge_delta = enc_good_total - sp1_retry_edges_start;
      if (sp1_retry_current_ok &&
          enc_abs > SP1_RETRY_MIN_RPM &&
          edge_delta >= SP1_RETRY_MIN_EDGES)
      {
        if (sp1_retry_motion_us == 0u) sp1_retry_motion_us = now_us;
        sp1_retry_motion_ms = (now_us - sp1_retry_motion_us) / 1000u;
        if ((now_us - sp1_retry_motion_us) >= SP1_RETRY_MOTION_US)
        {
          sp1_retry_state      = SP1_RETRY_IDLE;
          sp1_retry_attempts   = 0u;
          sp1_retry_current_ok = 0u;
          sp1_retry_motion_us  = 0u;
          sp1_retry_reason     = 2u;   /* успех */
          sp1_stall_cond       = 0u;
          sp1_stall_ms         = 0u;
          sp1_stall_us         = 0u;
        }
      }
      else
      {
        sp1_retry_motion_us = 0u;
        sp1_retry_motion_ms = 0u;
      }

      if (sp1_retry_state == SP1_RETRY_ACTIVE)
      {
        if (sp1_retry_current_ok &&
            (now_us - sp1_retry_current_us) > SP1_RETRY_HOLD_US)
        {
          sp1_retry_motion_ms = (sp1_retry_motion_us != 0u) ?
                                (now_us - sp1_retry_motion_us) / 1000u : 0u;
          trip_set(TRIP_STALL);
          sp1_retry_state = SP1_RETRY_FAILED;
          sp1_retry_reason = 4u;   /* нет устойчивого движения за hold */
          sp1_retry_motion_us = 0u;
          sp1_stall_cond  = 0u;
          sp1_stall_ms    = 0u;
        }
        else if (!sp1_retry_current_ok &&
                 (now_us - sp1_retry_start_us) > SP1_RETRY_MAX_US)
        {
          sp1_retry_motion_ms = 0u;
          trip_set(TRIP_STALL);
          sp1_retry_state = SP1_RETRY_FAILED;
          sp1_retry_reason = 3u;   /* ток не набрался */
          sp1_stall_cond  = 0u;
          sp1_stall_ms    = 0u;
        }
      }
    }
    else
    {
      /* IDLE: обычный детектор, затем одна попытка восстановления. */
      /* Жёсткие блокиры отменяют подтверждение сразу. Шумные (ток 8 и
         «ЭДС не подтверждена» 9) допускают просадку до 20 мс. */
      uint16_t hard = 0u, soft = 0u;
      if (!mc_inverter_on)                                     hard |= (1u << 1);
      if (ol_mode)                                             hard |= (1u << 2);
      if (tq_mode)                                             hard |= (1u << 3);
      if (soft_start < (uint32_t)PWM_MAX)                      hard |= (1u << 4);
      if (mc_rpm_set < (int32_t)MC_SP1_MIN_RPM)                hard |= (1u << 5);
      if (mc_rpm_meas <= SP1_STALL_HI_RPM)                     hard |= (1u << 6);
      if (mc_duty >= (uint32_t)SP1_STALL_DUTY)                 hard |= (1u << 7);
      if (i_block)                                             hard |= (1u << 8);
      if (!(enc_stall && emf_stall))
      {
        if (!u_fresh || !enc_stall) hard |= (1u << 9);   /* датчик/энкодер против */
        else                        soft |= (1u << 9);   /* ЭДС в серой зоне */
      }
      if (emf_moving)                                          hard |= (1u << 10);

      blk = (uint16_t)(hard | soft);
      sp1_stall_block = blk;
      sp1_stall_cond  = (hard == 0u) ? 1u : 0u;

      if (hard || cancel)
      {
        sp1_stall_us  = 0u;
        sp1_stall_ms  = 0u;
        sp1_blk_since = 0u;
      }
      else if (soft)
      {
        if (sp1_blk_since == 0u) sp1_blk_since = now_us;
        if ((now_us - sp1_blk_since) > 20000u)
        {
          sp1_stall_us = 0u;
          sp1_stall_ms = 0u;
        }
        else if (sp1_stall_us != 0u)
        {
          sp1_stall_ms = (now_us - sp1_stall_us) / 1000u;
        }
      }
      else
      {
        sp1_blk_since = 0u;
        if (sp1_stall_us == 0u) sp1_stall_us = now_us;
        sp1_stall_ms = (now_us - sp1_stall_us) / 1000u;
        if ((now_us - sp1_stall_us) > SP1_STALL_US &&
            sp1_retry_attempts == 0u)
        {
          sp1_retry_state      = SP1_RETRY_ACTIVE;
          sp1_retry_attempts   = 1u;
          sp1_retry_current_ok = 0u;
          sp1_retry_motion_us  = 0u;
          sp1_retry_motion_ms  = 0u;
          sp1_retry_edges_start = enc_good_total;
          sp1_retry_reason     = 1u;   /* активна */
          sp1_retry_start_us   = now_us;
          sp1_retry_current_us = 0u;
          sp_kick_reset        = 1u;
          sp1_stall_hits++;
          sp1_stall_us         = 0u;
          sp1_stall_ms         = 0u;
        }
      }
    }
  }

  /* Автомат бездатчикового пуска: на такте контура, после обновления
     измерений и уставки. При MC_SL_START_ENABLE 0 функция пустая. */
  mc_sl_start_step();

  /* --- Трассировка: пишем КАЖДЫЙ вызов контура (225 Гц) ------------------
     Телеметрия 10 Гц не видит колебаний с периодом 100..300 мс — а именно
     они и разбираются («волны» под нагрузкой). Кольцо на 128 отсчётов —
     0.57 с. Запись замирает, пока идёт выгрузка по TD: иначе провернуть
     кольцо успеет раньше, чем USB отдаст первую сотню строк. */
  if (!mc_trace_dump_req)
  {
    LoopTrace_t *tr = &loop_trace[loop_trace_idx];
    int32_t iv = (mc_i_meas < 0) ? -mc_i_meas : mc_i_meas;
    int32_t ir = (mc_i_ref  < 0) ? -mc_i_ref  : mc_i_ref;

    tr->u     = (int16_t)(((uint64_t)mc_duty * line_voltage * 141ULL) / 1000ULL / 100ULL);
    tr->i     = (int16_t)(iv / (I_CNT_PER_A / 100));    /* 0.01 А */
    tr->w_est = (int16_t)mc_rpm_est;
    tr->w_enc = (int16_t)mc_rpm_enc;
    tr->w_meas = (int16_t)mc_rpm_meas;                  /* то, что видит ПИД */
    tr->w_set = (int16_t)mc_rpm_set;
    tr->iref  = (int16_t)(ir / (I_CNT_PER_A / 100));    /* 0.01 А */
    tr->duty  = (uint16_t)mc_duty;

    loop_trace_idx = (uint16_t)((loop_trace_idx + 1u) % LOOP_TRACE_N);
    if (loop_trace_cnt < LOOP_TRACE_N) loop_trace_cnt++;

    /* --- Триггер события (TD1) -------------------------------------------
       Пока событие не случилось, кольцо просто крутится. Сработал порог —
       пишем ещё TRACE_POST_N отсчётов, затем замораживаем и запускаем
       выгрузку: в файле окажется и предыстория, и реакция на событие. */
    if (trace_arm && !trace_trig)
    {
      int32_t de = mc_rpm_set - mc_rpm_enc;
      if (de < 0) de = -de;
      if (de > TRACE_TRIG_RPM)
      {
        trace_trig = 1u;
        trace_post = TRACE_POST_N;
      }
    }
    else if (trace_trig)
    {
      if (trace_post > 0u && --trace_post == 0u)
      {
        trace_trig = 0u;
        trace_arm  = 0u;
        mc_trace_dump_req = 1u;   /* запись встанет, начнётся выгрузка */
      }
    }
  }
}

/* ==========================================================================
 *  КНОПКА
 * ========================================================================== */
static void button_task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t hw = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4) ? 0u : 1u;  /* LOW = ВКЛ */
  uint32_t next;

  if (inverter_sw == 0)
  {
    if (hw != btn_raw_prev) { btn_deb_tick = now; btn_raw_prev = hw; }
    next = ((now - btn_deb_tick) > BTN_DEB_MS) ? hw : mc_inverter_on;
  }
  else
  {
    next = (inverter_sw == 1) ? 1u : 0u;
    btn_raw_prev = hw; btn_deb_tick = now;
  }

  /* Выход заперт до UL1: тумблер и ON не действуют. */
  if (!mc_armed) next = 0;

  /* Новый пуск — только по фронту запроса, а не по его уровню. После
     аппаратного срыва mc_inverter_on уже 0, а тумблер может остаться
     включённым: без проверки фронта цикл снова поднимал бы MOE и пускал
     двигатель в ту же аварию каждый блок АЦП. Снять TRIP_HW можно
     выключением/включением тумблера, командой ON после HB или RS. */
  uint8_t start_edge = (next && !start_prev) ? 1u : 0u;

  if (next && !mc_inverter_on && start_edge)
  {
    /* ПОЛНЫЙ СБРОС при каждом пуске. Раньше trac_duty, mode0_oc_cnt и
       thermal_integral были static и сохранялись между пусками: после
       срабатывания токового потолка следующий пуск начинался с нулевого
       разрешённого ШИМ, и мотор просто не трогался с места. */
    control_reset(1);
    thermal_integral = 0;
    on_tick = now;
    start_tick = now;
    /* защёлки: перегрузку по току и обрыв энкодера кнопка снимает
       (обрыв датчика — не износ, его осмысленно пробовать повторно).
       Стоянка под током — тоже не износ, а лимит времени — снимаем. */
    if (mc_trip == TRIP_OC || mc_trip == TRIP_ENC ||
        mc_trip == TRIP_TQ_HOLD) mc_trip = TRIP_NONE;
    /* Аппаратная авария по TIM1_BKIN тоже снимается кнопкой: ключ уже
       погашен железом, здесь возвращаем MOE (RS делал бы то же самое).
       MOE поднимается ТОЛЬКО при снятии TRIP_HW: если активна защёлка,
       которую кнопка не снимает (PEAK/THERMAL/OVERSPEED), выход остаётся
       закрытым — иначе состояние противоречиво: «авария есть, выход жив». */
    if (mc_trip == TRIP_HW)
    {
      mc_trip = TRIP_NONE;
      __HAL_TIM_MOE_ENABLE(&htim1);
    }
  }
  if (!next && mc_inverter_on)
  {
    control_reset(2);
  }
  mc_inverter_on = next;
  start_prev     = next;

  /* Авторазблокировка после старта: один раз, через заданное время.
     Позволяет работать без панели (тумблер + задатчики). */
  if (!arm_auto_done && arm_delay_ms &&
      HAL_GetTick() >= arm_delay_ms)
  {
    arm_auto_done = 1;
    if (!mc_armed) mc_armed = 1;
  }
}

/* ==========================================================================
 *  ТЕЛЕМЕТРИЯ — формат кадров сохранён, ПК-софт менять не нужно
 * ========================================================================== */
static char zbuf[384];   /* отчёт AR/MD и дамп зон */

static uint8_t zone_try = 0;   /* сколько тиков уже пытались отдать таблицу зон */

static void zones_dump(void)
{
  int n = snprintf(zbuf, sizeof(zbuf), "{\"zones\":[");
  for (int i = 0; i < ZONES_N && n > 0 && n < (int)sizeof(zbuf) - 24; i++)
    n += snprintf(zbuf + n, sizeof(zbuf) - n, "%s[%ld,%ld,%ld,%ld]",
                  i ? "," : "",
                  (long)zone_rpm[i], (long)zone_kp[i],
                  (long)zone_ki[i], (long)zone_kd[i]);
  n += snprintf(zbuf + n, sizeof(zbuf) - n, "]}\r\n");

  if (n > 0 && n < (int)sizeof(zbuf))
  {
    uint8_t usb_ok  = (CDC_Transmit_FS((uint8_t *)zbuf, (uint16_t)n) == USBD_OK) ? 1u : 0u;
    uint8_t wifi_ok = mc_wifi_send(zbuf, (uint16_t)n);

    /* Таблица ушла хотя бы одному потребителю — запрос закрыт: и тюнер по USB,
       и панель по Wi-Fi получают её одинаково. Если не вышло ни там, ни там,
       повторяем, но не дольше пяти тиков. Иначе без USB-хоста
       CDC_Transmit_FS вечно возвращает BUSY, флаг не снимался, и telemetry()
       замолкала до перезагрузки — нажатие «Выгрузить зоны» по Wi-Fi глушило
       телеметрию целиком. */
    if (usb_ok || wifi_ok)     { mc_zone_dump_req = 0; zone_try = 0; }
    else if (++zone_try >= 5u) { mc_zone_dump_req = 0; zone_try = 0; }
  }
  else
  {
    mc_zone_dump_req = 0;
    zone_try = 0;
  }
}

/* --- Окно усреднения для калибровочного прогона бездатчикового привода ---
   Зачем: при подгонке модели U = I*R + k*Ф(I)*w нужны УСТАНОВИВШИЕСЯ точки.
   Кадр телеметрии идёт 10 раз в секунду, поэтому окно из 10 кадров ≈ 1 с.
   В кадр уходят средние и признак st: 1 — за окно U, I и обороты почти
   не менялись, точка пригодна для подгонки; 0 — переходный процесс.
   Считаются свои суммы, счётчики и min/max — на контур не влияет. */
#define CAL_WIN_MS 1000u   /* окно стабильности по времени, не по числу кадров */
static uint32_t cal_su, cal_si, cal_sw;
static uint32_t cal_u_lo, cal_u_hi, cal_i_lo, cal_i_hi, cal_w_lo, cal_w_hi;
static uint16_t cal_n;
static uint32_t cal_t0;                   /* начало окна, мс */
static uint32_t cal_seq;                  /* номер завершённого окна */
static uint32_t cal_u, cal_i, cal_w;      /* средние за последнее окно */
static uint8_t  cal_st;                   /* 1 = точка установившаяся */
static uint32_t cal_u_prev, cal_i_prev;   /* средние прошлого окна */
static uint8_t  cal_have_prev;            /* 1 = есть прошлое окно */
static uint8_t  cal_drift;                /* 1 = дрейф средних U/I */
static uint8_t  cal_src_win;              /* источник U, с которым начато окно */
static uint8_t  cal_src_mixed;            /* 1 = внутри окна источник менялся */

static void cal_accum(uint32_t u, uint32_t i, int32_t w, uint8_t src)
{
  uint32_t ww = (uint32_t)(w < 0 ? -w : w);

  if (cal_n == 0u)
  {
    cal_t0 = HAL_GetTick();
    cal_su = cal_si = cal_sw = 0u;
    cal_u_lo = cal_u_hi = u;
    cal_i_lo = cal_i_hi = i;
    cal_w_lo = cal_w_hi = ww;
    cal_src_win = src;
    cal_src_mixed = 0u;
  }
  else if (src != cal_src_win)
  {
    cal_src_mixed = 1u;   /* окно смешало шкалы — его средние не годятся */
  }
  cal_su += u; cal_si += i; cal_sw += ww;
  if (u < cal_u_lo)  { cal_u_lo = u; }
  if (u > cal_u_hi)  { cal_u_hi = u; }
  if (i < cal_i_lo)  { cal_i_lo = i; }
  if (i > cal_i_hi)  { cal_i_hi = i; }
  if (ww < cal_w_lo) { cal_w_lo = ww; }
  if (ww > cal_w_hi) { cal_w_hi = ww; }
  cal_n++;

  if ((HAL_GetTick() - cal_t0) >= CAL_WIN_MS)
  {
    cal_u = cal_su / cal_n;
    cal_i = cal_si / cal_n;
    cal_w = cal_sw / cal_n;
    /* Установившийся режим — по ДРЕЙФУ СРЕДНИХ между окнами, а не по
       размаху мгновенных U/I: размах — это шум контура тока/ШИМ, он
       симметричен и средним не мешает. Обороты оставляем по размаху:
       механический провал делает точку непригодной. */
    {
      uint8_t st = ((cal_w_hi - cal_w_lo) <= 40u) ? 1u : 0u;
      cal_drift = 0u;
      if (cal_have_prev)
      {
        uint32_t du = (cal_u > cal_u_prev) ? (cal_u - cal_u_prev) : (cal_u_prev - cal_u);
        uint32_t di = (cal_i > cal_i_prev) ? (cal_i - cal_i_prev) : (cal_i_prev - cal_i);
        if (du > 30u || di > 150u) { cal_drift = 1u; st = 0u; }  /* U>3 В (30 dV), I>150 отсч. */
      }
      cal_u_prev = cal_u;
      cal_i_prev = cal_i;
      cal_have_prev = 1u;
      /* Смена источника внутри окна — точка непригодна: средние собраны
         из двух шкал (датчик ×UK и формула). */
      if (cal_src_mixed) st = 0u;
      cal_st = st;
    }
    cal_seq++;
    cal_n = 0u;
  }
}

/* ==========================================================================
 *  АВТОНАСТРОЙКА МОДЕЛИ (AUTOTUNE)
 *
 *  Оператор держит обороты (SP0, энкодер) и нагружает мотор по просьбе
 *  прошивки. Для каждой токовой точки ждём установившееся окно (cal_accum:
 *  1 с, обороты ±20, ток ±0.05 А, напряжение ±1 В), усредняем e и w и
 *  считаем k = Σ(e·w)/Σw². 5 точек подгонки, затем 2 контрольные.
 *  Сохранение — только по AS, после PASS и на остановленном моторе.
 *  V1: модель заменяется сразу после FIT (до сохранения), чтобы контрольные
 *  точки проверяли именно её; при провале AS ничего не пишет.
 * ========================================================================== */
#define CAL_FLASH_ADDR  0x0801F800u
#define CAL_MAGIC       0x43414C32u   /* "CAL2": точки тока и R модели */
#define CAL_NFIT        5u
#define CAL_NHOLD       2u
#define CAL_NPTS        (CAL_NFIT + CAL_NHOLD)
#define CAL_WINS        3u
#define CAL_I_TOL_MA    100
#define CAL_I_TOL_MIN_MA 40       /* нижняя граница нормированного допуска, мА */
#define CAL_I_TOL_PCT   10        /* допуск в % от точки */
#define CAL_AT_STEP_RPM 15        /* шаг автоподбора оборотов за окно, об/мин */
#define CAL_AT_STEP_MAX 45        /* предел пропорционального шага, об/мин */
#define CAL_AT_STICK    2u        /* сколько окон держим направление до реверса */
#define CAL_AT_STALL_WINS 5u      /* окон «упор в низ + ток ниже точки» -> отказ */
#define CAL_AT_RPM_MIN  400       /* ниже не спускаемся: мала ЭДС, модель негодна */
#define CAL_ERR_MAX_PM  100
#define CAL_TMO_MS      60000u     /* таймаут точки: оператор не успел */
#define CAL_K_MIN_UV    3000       /* правдоподобные пределы k, мкВ/(об/мин) */
#define CAL_K_MAX_UV    80000
#define CAL_K_MONO_PCT  10         /* допустимый спад k к соседней точке, % */

static const uint16_t cal_i_def[CAL_NPTS] =
  { 600u, 900u, 1200u, 1500u, 1800u, 1050u, 1650u };

/* Точки тока модели — теперь часть сохраняемой модели: команда ML меняет
   их вместе с kФ, поэтому массив не const. */
static uint16_t calx_i_ma[CAL_NPTS] =
  { 600u, 900u, 1200u, 1500u, 1800u, 1050u, 1650u };

typedef enum
{
  CALX_OFF = 0, CALX_CHECK, CALX_WAIT, CALX_COLLECT,
  CALX_FIT, CALX_HOLD, CALX_DONE, CALX_FAIL
} calx_state_t;

typedef struct
{
  uint32_t magic;
  uint16_t n;
  uint16_t rsv;
  uint16_t i_ma[CAL_NPTS];
  int32_t  k_uv[CAL_NPTS];
  uint32_t r_mohm;      /* R обмотки модели, мОм */
  uint32_t crc;
} CalBlob_t;

static calx_state_t calx_state = CALX_OFF;
static uint8_t  calx_idx = 0u;
static uint8_t  calx_wins = 0u;
static float    calx_se = 0.0f, calx_sw = 0.0f;
static float    calx_w0 = 0.0f;        /* скорость первого окна серии */
static float    calx_hw0 = 0.0f;       /* то же для контрольных окон */
static int32_t  calx_k_uv[CAL_NPTS];
static uint8_t  calx_pass = 0u;
static uint8_t  calx_err_pm[CAL_NHOLD];
static uint8_t  calx_model_ok = 0u;
static uint16_t calx_mi[CAL_NFIT];
static float    calx_mk[CAL_NFIT];
static uint8_t  calx_dump_try = 0u;
static uint8_t  calx_rep_over = 0u;     /* сколько отчётов не влезло */
static uint32_t calx_last_seq = 0u;    /* последнее обработанное окно cal_accum */
static uint32_t calx_t0 = 0u;          /* начало текущей точки, мс */
static uint8_t  calx_at_sw  = 0u;      /* прежний rpm_virt_sw до AT */
static uint32_t calx_at_rpm = 0u;      /* прежний rpm_virt до AT */
static int8_t   calx_at_dir   = 0;     /* -1/0/+1 — залипшее направление nudge */
static uint8_t  calx_at_stick = 0u;    /* окон в текущем направлении */
static uint8_t  calx_at_lowwin = 0u;   /* окон подряд «внизу и мало тока» */
static uint8_t  calx_hwins = 0u;       /* принятых окон контрольной точки */
static uint32_t calx_hsum = 0u;        /* сумма ошибок контрольной, промилле */
static uint8_t  calx_hmax[CAL_NHOLD];  /* максимум ошибки контрольной, промилле */
static uint8_t  calx_fail = 0u;        /* причина FAIL: 1 авария, 2 режим,
                                          3 таймаут, 4 fit, 5 holdout,
                                          6 отказ старта, 7 режим защиты,
                                          8 изменение защит,
                                          9 защиты выключены,
                                          10 изменены CL/UV */
static uint8_t  calx_snap[4];          /* thermal/max/hw/torque на старте */
static uint32_t calx_snap_cl, calx_snap_uv;   /* ток-лимит и напряжение на старте */
static uint8_t  calx_save_ok = 0u;     /* результат последнего AS */

volatile uint8_t mc_cal_start_req = 0u;
volatile uint8_t mc_cal_abort_req = 0u;
volatile uint8_t mc_cal_save_req  = 0u;
volatile uint8_t mc_cal_dump_req  = 0u;
static volatile uint8_t mc_model_save_req = 0u;  /* ML: записать модель во Flash */
static uint8_t mc_model_rej = 0u;                /* ML/MX отклонены (видно в отчёте) */
static volatile uint8_t calx_stop_seen = 0u;  /* выход пропадал между шагами */

static float est_kphi(float i);

#define CAL_LEGACY_MAGIC 0x43414C31u   /* "CAL1": модель без R */
#define CAL_LEGACY_CRC   52u            /* CAL1 без R: 4+2+2+14+28 = 50, до 52 */

static uint32_t calx_crc_n(const void *ptr, uint32_t len)
{
  const uint8_t *p = (const uint8_t *)ptr;
  uint32_t crc = 0xA5A5A5A5u;
  for (uint32_t i = 0; i < len; i++)
    crc = (crc << 5) ^ (crc >> 27) ^ p[i];
  return crc;
}

static uint32_t calx_crc(const CalBlob_t *b)
{
  return calx_crc_n(b, sizeof(CalBlob_t) - 4u);
}

static void calx_clear(void)
{
  calx_idx = 0u;
  calx_wins = 0u;
  calx_se = 0.0f;
  calx_sw = 0.0f;
  calx_pass = 0u;
  calx_last_seq = 0u;
  calx_t0 = 0u;
  calx_hwins = 0u;
  calx_hsum = 0u;
  calx_fail = 0u;
  calx_save_ok = 0u;
  calx_at_dir    = 0;
  calx_at_stick  = 0u;
  calx_at_lowwin = 0u;
  for (uint32_t i = 0; i < CAL_NHOLD; i++) calx_hmax[i] = 0u;
  for (uint32_t i = 0; i < CAL_NPTS; i++) calx_k_uv[i] = 0;
  for (uint32_t i = 0; i < CAL_NHOLD; i++) calx_err_pm[i] = 0u;
}

/* Нормированный допуск тока: ±10 % точки, но не меньше 40 мА.
   Абсолютные ±100 мА на точке 400 мА — это ±25 %, шум выбивает окно. */
static int32_t calx_tol_ma(int32_t tgt)
{
  int32_t t = (tgt * CAL_I_TOL_PCT) / 100;
  if (t < CAL_I_TOL_MIN_MA) t = CAL_I_TOL_MIN_MA;
  return t;
}

/* Сдвиг виртуального задатчика оборотов на dw (об/мин).
   AT ведёт вал сама: ниже ток — ниже обороты (растёт противо-ЭДС наоборот).
   Только при живом выходе и без аварии. */
static void calx_nudge_rpm(int32_t dw)
{
  if (!mc_inverter_on || mc_trip != TRIP_NONE) return;
  int32_t w = rpm_virt_sw
      ? (int32_t)rpm_virt
      : (int32_t)(rpm_lo + ((mc_pot_raw * (rpm_hi - rpm_lo)) / (ADC_FULL - 80)));
  w += dw;
  if (w < CAL_AT_RPM_MIN)  w = CAL_AT_RPM_MIN;
  if (w < (int32_t)rpm_lo) w = (int32_t)rpm_lo;
  if (w > (int32_t)rpm_hi) w = (int32_t)rpm_hi;
  rpm_virt    = (uint32_t)w;
  rpm_virt_sw = 1u;
}

static void calx_rpm_restore(void)
{
  rpm_virt_sw = calx_at_sw;
  rpm_virt    = calx_at_rpm;
}

static void calx_use_model(void)
{
  for (uint32_t i = 0; i < CAL_NFIT; i++)
  {
    calx_mi[i] = calx_i_ma[i];
    calx_mk[i] = (float)calx_k_uv[i] / 1000000.0f;   /* мкВ/об/мин -> В/об/мин */
  }
  calx_model_ok = 1u;
}

/* --- Откат неудачной автонастройки -------------------------------------
   AT очищает таблицу kФ и заполняет её по точкам. Если прогон прерван
   (авария, таймаут, AX), в RAM остались нули — SP1 считать не может.
   Поэтому перед стартом запоминаем модель, а при FAIL возвращаем её. */
static uint16_t calx_bak_i[CAL_NPTS];
static int32_t  calx_bak_k[CAL_NPTS];
static float    calx_bak_r = 6.0f;
static uint8_t  calx_bak_ok = 0u;

static void calx_model_backup(void)
{
  for (uint32_t i = 0; i < CAL_NPTS; i++)
  {
    calx_bak_i[i] = calx_i_ma[i];
    calx_bak_k[i] = calx_k_uv[i];
  }
  calx_bak_r = est_r_ohm;
  calx_bak_ok = 1u;
}

static void calx_model_restore(void)
{
  if (!calx_bak_ok) return;
  for (uint32_t i = 0; i < CAL_NPTS; i++)
  {
    calx_i_ma[i] = calx_bak_i[i];
    calx_k_uv[i] = calx_bak_k[i];
  }
  est_r_ohm = calx_bak_r;
  calx_use_model();
  calx_bak_ok = 0u;
}

/* Кандидатная таблица для контрольных точек: считается по fit, но в контур
   НЕ подставляется, пока holdout не пройден. Иначе провалившаяся модель
   работала бы до перезагрузки. */
static float calx_k_cand(float i)
{
  if (i <= (float)calx_i_ma[0] / 1000.0f)
    return ((float)calx_k_uv[0] / 1000000.0f) *
           (i / ((float)calx_i_ma[0] / 1000.0f));
  for (uint32_t k = 1u; k < CAL_NFIT; k++)
  {
    float ik = (float)calx_i_ma[k] / 1000.0f;
    if (i <= ik)
    {
      float ip = (float)calx_i_ma[k - 1u] / 1000.0f;
      float kp = (float)calx_k_uv[k - 1u] / 1000000.0f;
      float kk = (float)calx_k_uv[k] / 1000000.0f;
      return kp + (kk - kp) * (i - ip) / (ik - ip);
    }
  }
  return (float)calx_k_uv[CAL_NFIT - 1u] / 1000000.0f;
}

/* Последняя калибровка (02.12.2026): 9385/14278/19630/23764/28431 мкВ/(об/мин).
   Резерв на случай, если страница калибровки стёрта (mass erase при прошивке).
   Используется ТОЛЬКО когда Flash пуст или CRC неверен; AT+AS её заменят. */
static const int32_t  cal_fb_k_uv[CAL_NFIT] = { 9385, 14278, 19630, 23764, 28431 };

static void calx_use_fallback(void)
{
  for (uint32_t i = 0; i < CAL_NPTS; i++) calx_i_ma[i] = cal_i_def[i];
  for (uint32_t i = 0; i < CAL_NFIT; i++)
  {
    calx_k_uv[i] = cal_fb_k_uv[i];
  }
  for (uint32_t i = CAL_NFIT; i < CAL_NPTS; i++)
  {
    calx_k_uv[i] = 0;
  }
  est_r_ohm = 6.0f;
  calx_use_model();
}

static void calx_load(void)
{
  if (!flash_ok) return;
  const CalBlob_t *b = (const CalBlob_t *)CAL_FLASH_ADDR;
  uint8_t legacy = 0u;
  /* У CAL1 поле crc лежало по смещению 52 — на месте нового r_mohm.
     Поэтому b->crc (смещение 56) для старой записи читает мусор:
     старый CRC берём явно по смещению. */
  uint32_t legacy_crc = 0u;
  memcpy(&legacy_crc, (const uint8_t *)b + CAL_LEGACY_CRC, sizeof(legacy_crc));
  if (b->magic == CAL_LEGACY_MAGIC && b->n == CAL_NPTS &&
      legacy_crc == calx_crc_n(b, CAL_LEGACY_CRC))
  {
    legacy = 1u;
  }
  else if (b->magic != CAL_MAGIC || b->n != CAL_NPTS || b->crc != calx_crc(b))
  {
    calx_use_fallback();
    return;
  }
  /* Проверяем только fit-точки: у контрольных k не считается и равен 0. */
  for (uint32_t i = 0; i < CAL_NFIT; i++)
    if (b->k_uv[i] <= 0)
    {
      calx_use_fallback();
      return;
    }
  /* Точки тока тоже из модели: фит-точки должны возрастать и попадать
     в разумный диапазон, иначе модель не применяем. */
  for (uint32_t i = 0; i < CAL_NFIT; i++)
  {
    uint16_t t = b->i_ma[i];
    if (t < 100u || t > 3000u || (i > 0u && t <= b->i_ma[i - 1u]))
    {
      calx_use_fallback();
      return;
    }
  }
  for (uint32_t i = 0; i < CAL_NPTS; i++) calx_i_ma[i] = b->i_ma[i];
  est_r_ohm = legacy ? 6.0f
                     : ((b->r_mohm >= 500u && b->r_mohm <= 200000u)
                          ? (float)b->r_mohm / 1000.0f : 6.0f);
  for (uint32_t i = 0; i < CAL_NPTS; i++) calx_k_uv[i] = b->k_uv[i];
  calx_use_model();
}

static void calx_save(void)
{
  if (!flash_ok) return;          /* на 64-КБ части страницы калибровки нет */

  CalBlob_t b = {0};
  b.magic = CAL_MAGIC;
  b.n = CAL_NPTS;
  for (uint32_t i = 0; i < CAL_NPTS; i++)
  {
    b.i_ma[i] = calx_i_ma[i];
    b.k_uv[i] = calx_k_uv[i];
  }
  b.crc = 0u;
  b.r_mohm = (uint32_t)(est_r_ohm * 1000.0f + 0.5f);
  b.crc = calx_crc(&b);

  FLASH_EraseInitTypeDef f = {0};
  uint32_t err = 0;
  f.TypeErase   = FLASH_TYPEERASE_PAGES;
  f.PageAddress = CAL_FLASH_ADDR;
  f.NbPages     = 1;
  HAL_FLASH_Unlock();
  HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&f, &err);
  if (st == HAL_OK)
  {
    for (uint32_t i = 0; i < (sizeof(CalBlob_t) + 3u) / 4u; i++)
      if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, CAL_FLASH_ADDR + i * 4u,
                            ((const uint32_t *)&b)[i]) != HAL_OK)
      {
        st = HAL_ERROR;
        break;
      }
  }
  HAL_FLASH_Lock();

  /* Обратное чтение: AS считается успешным только если во Flash лежит
     ровно записанный blob с верной CRC. */
  {
    const CalBlob_t *chk = (const CalBlob_t *)CAL_FLASH_ADDR;
    calx_save_ok = (st == HAL_OK && chk->magic == CAL_MAGIC &&
                    chk->n == CAL_NPTS && chk->crc == calx_crc(chk)) ? 1u : 0u;
  }
}

/* --- Модель как текст (MD/ML/MX) ---------------------------------------
   ML<10 чисел>,<R мОм>: точки (ток, kФ) и R. Уходит в страницу калибровки.
   MX — стереть и вернуть заводскую таблицу. */
uint8_t mc_model_set(const uint16_t *i_ma, const int32_t *k_uv, uint32_t r_mohm)
{
  uint8_t bad = 0u;
  /* Модель меняют только на полностью остановленном мосту: выход снят,
     задание тока нулевое, вал не выбегает. */
  if (mc_inverter_on || mc_duty != 0u || mc_i_ref != 0 ||
      mc_rpm_meas > 30 || mc_rpm_meas < -30) bad = 1u;
  for (uint32_t i = 0; i < CAL_NFIT && !bad; i++)
  {
    if (i_ma[i] < 100u || i_ma[i] > 3000u) bad = 1u;
    else if (k_uv[i] < CAL_K_MIN_UV || k_uv[i] > CAL_K_MAX_UV) bad = 1u;
    else if (i > 0u && i_ma[i] <= i_ma[i - 1u]) bad = 1u;
    /* kФ последовательного мотора растёт с током: спад к соседней точке
       допускаем не больше CAL_K_MONO_PCT (шум калибровки), но не разворот. */
    else if (i > 0u && (int64_t)k_uv[i] * 100 <
                          (int64_t)k_uv[i - 1u] * (100 - CAL_K_MONO_PCT)) bad = 1u;
  }
  if (!bad && (r_mohm < 500u || r_mohm > 200000u)) bad = 1u;
  if (bad)
  {
    if (mc_model_rej < 255u) mc_model_rej++;
    return 0u;
  }

  for (uint32_t i = 0; i < CAL_NPTS; i++)
  {
    if (i < CAL_NFIT)
    {
      calx_i_ma[i] = i_ma[i];
      calx_k_uv[i] = k_uv[i];
    }
    else
    {
      calx_k_uv[i] = 0;
    }
  }
  /* Контрольные точки автонастройки — середины пар fit-точек
     (для заводской таблицы это 1050 и 1650 мА). Нули здесь сломали бы AT. */
  calx_i_ma[CAL_NFIT]     = (uint16_t)((i_ma[1] + i_ma[2]) / 2u);
  calx_i_ma[CAL_NFIT + 1] = (uint16_t)((i_ma[3] + i_ma[4]) / 2u);
  est_r_ohm = (float)r_mohm / 1000.0f;
  calx_use_model();
  /* Прежний PASS и результат AS к новой модели не относятся. */
  calx_pass = 0u;
  calx_save_ok = 0u;
  calx_state = CALX_OFF;
  mc_model_save_req = 1u;   /* запись во Flash — в главном цикле */
  return 1u;
}

void mc_model_erase(void)
{
  if (mc_inverter_on || mc_duty != 0u || mc_i_ref != 0 ||
      mc_rpm_meas > 30 || mc_rpm_meas < -30)
  {
    if (mc_model_rej < 255u) mc_model_rej++;
    return;
  }
  calx_use_fallback();
  if (flash_ok)
  {
    FLASH_EraseInitTypeDef f = {0};
    uint32_t err = 0;
    f.TypeErase   = FLASH_TYPEERASE_PAGES;
    f.PageAddress = CAL_FLASH_ADDR;
    f.NbPages     = 1;
    HAL_FLASH_Unlock();
    HAL_FLASHEx_Erase(&f, &err);
    HAL_FLASH_Lock();
  }
  calx_save_ok = 0u;
  calx_pass = 0u;
  calx_state = CALX_OFF;
}

static void calx_report(void)
{
  uint32_t tgt = (calx_idx < CAL_NPTS) ? calx_i_ma[calx_idx] : 0u;
  uint32_t now = HAL_GetTick();
  uint32_t left = (calx_t0 != 0u && (now - calx_t0) < CAL_TMO_MS)
                    ? (CAL_TMO_MS - (now - calx_t0)) : 0u;
  int n = snprintf(zbuf, sizeof(zbuf),
    "{\"cal\":{\"st\":%u,\"pt\":%u,\"target_ma\":%lu,\"pass\":%u,\"why\":%u,"
    "\"left_ms\":%lu,\"sok\":%u,\"rov\":%u,\"mr\":%u,\"k\":[",
    (unsigned)calx_state, (unsigned)calx_idx, (unsigned long)tgt,
    (unsigned)calx_pass, (unsigned)calx_fail, (unsigned long)left,
    (unsigned)calx_save_ok, (unsigned)calx_rep_over, (unsigned)mc_model_rej);
  if (n < 0 || n >= (int)sizeof(zbuf)) { calx_rep_over = 1u; mc_cal_dump_req = 0u; return; }
  for (uint32_t i = 0; i < CAL_NPTS; i++)
  {
    int m = snprintf(zbuf + n, sizeof(zbuf) - n, "%s%ld", i ? "," : "",
                     (long)calx_k_uv[i]);
    if (m < 0 || m >= (int)sizeof(zbuf) - n) { calx_rep_over = 1u; mc_cal_dump_req = 0u; return; }
    n += m;
  }
  {
    int m = snprintf(zbuf + n, sizeof(zbuf) - n,
                     "],\"err\":[%u,%u],\"emax\":[%u,%u],\"mdl\":\"",
                     (unsigned)calx_err_pm[0], (unsigned)calx_err_pm[1],
                     (unsigned)calx_hmax[0], (unsigned)calx_hmax[1]);
    if (m < 0 || m >= (int)sizeof(zbuf) - n) { calx_rep_over = 1u; mc_cal_dump_req = 0u; return; }
    n += m;
    for (uint32_t i = 0; i < CAL_NFIT; i++)
    {
      m = snprintf(zbuf + n, sizeof(zbuf) - n, "%u,%ld,",
                   (unsigned)calx_i_ma[i], (long)calx_k_uv[i]);
      if (m < 0 || m >= (int)sizeof(zbuf) - n) { calx_rep_over = 1u; mc_cal_dump_req = 0u; return; }
      n += m;
    }
    m = snprintf(zbuf + n, sizeof(zbuf) - n, "%lu\"}}\r\n",
                 (unsigned long)(uint32_t)(est_r_ohm * 1000.0f + 0.5f));
    if (m < 0 || m >= (int)sizeof(zbuf) - n) { calx_rep_over = 1u; mc_cal_dump_req = 0u; return; }
    n += m;
  }

  if (n > 0 && n < (int)sizeof(zbuf))
  {
    uint8_t usb_ok  = (CDC_Transmit_FS((uint8_t *)zbuf, (uint16_t)n) == USBD_OK) ? 1u : 0u;
    uint8_t wifi_ok = mc_wifi_send(zbuf, (uint16_t)n);
    if (usb_ok || wifi_ok)     { mc_cal_dump_req = 0u; calx_dump_try = 0u; }
    else if (++calx_dump_try >= 5u) { mc_cal_dump_req = 0u; calx_dump_try = 0u; }
  }
  else
  {
    mc_cal_dump_req = 0u;
    calx_dump_try = 0u;
  }
}

static void calx_step(void)
{
  if (mc_cal_abort_req)
  {
    mc_cal_abort_req = 0u;
    /* После PASS (DONE) AX — это только останов выхода: результат
       калибровки сохраняем, иначе AS уже нечего писать во Flash. */
    if (calx_state != CALX_DONE)
    {
      calx_state = CALX_OFF;
      calx_clear();
      calx_model_restore();      /* AX до PASS: вернуть прежнюю модель */
      calx_rpm_restore();        /* и прежний задатчик оборотов */
    }
    calx_stop_seen = 0u;
    calx_trip_seen = 0u;
    return;
  }
  if (mc_cal_start_req)
  {
    mc_cal_start_req = 0u;
    if (calx_state == CALX_OFF || calx_state == CALX_DONE || calx_state == CALX_FAIL)
    {   /* повтор после PASS/FAIL: AX не обязателен, защёлка аварии проверится ниже */
      if (!mc_inverter_on || mc_trip != TRIP_NONE || calx_trip_seen)
      {
        calx_fail = 6u;          /* старт отклонён: инвертор/авария в окне запроса */
        calx_state = CALX_FAIL;
      }
      else if (current_prot_mode != 0u)
      {
        calx_fail = 7u;          /* калибровка только в рабочем режиме 0 */
        calx_state = CALX_FAIL;
      }
      else if (!hw_enable || !max_enable || !thermal_enable)
      {
        calx_fail = 9u;          /* обязательные защиты выключены */
        calx_state = CALX_FAIL;
      }
      else
      {
        calx_model_backup();
        calx_at_sw  = rpm_virt_sw;      /* AT возьмёт обороты на себя */
        calx_at_rpm = rpm_virt;
        calx_clear();
        calx_state = CALX_CHECK;
        calx_t0 = HAL_GetTick();
        calx_stop_seen = 0u;
        calx_trip_seen = 0u;
        calx_snap[0] = thermal_enable;
        calx_snap[1] = max_enable;
        calx_snap[2] = hw_enable;
        calx_snap[3] = torque_limit;
        calx_snap_cl = current_limit_set;
        calx_snap_uv = line_voltage;
        mc_cfg_save_req = 0u;      /* отложенные записи Flash не должны висеть */
        mc_cfg_reset_req = 0u;
        calx_last_seq = cal_seq;   /* начинать только с нового окна */
        cal_n = 0u;                /* прежнее частичное окно не в счёт */
      }
    }
  }
  if (mc_cal_save_req)
  {
    mc_cal_save_req = 0u;
    if (calx_state == CALX_DONE && calx_pass && !mc_inverter_on) calx_save();
  }
  if (mc_model_save_req)
  {
    mc_model_save_req = 0u;
    if (!mc_inverter_on) calx_save();      /* ML: модель во Flash */
  }
  if (mc_cal_dump_req) { calx_report(); return; }

  /* Пока идёт сбор, пропажа выхода или авария — немедленный отказ:
     точки после аварии всё равно негодные. */
  if ((calx_state == CALX_WAIT || calx_state == CALX_COLLECT ||
       calx_state == CALX_HOLD) &&
      (!mc_inverter_on || mc_trip != TRIP_NONE || calx_stop_seen || calx_trip_seen))
  {
    calx_fail = 1u;
    calx_state = CALX_FAIL;
    return;
  }

  /* Режим на время прогона зафиксирован: смена источника скорости, тяги
     или ручного режима делает точки негодными — сразу FAIL. */
  if ((calx_state == CALX_CHECK || calx_state == CALX_WAIT ||
       calx_state == CALX_COLLECT || calx_state == CALX_FIT ||
       calx_state == CALX_HOLD) &&
      (spd_src != 0u || ol_mode))   /* тяга разрешена: ток задаётся ручкой */
  {
    calx_fail = 2u;
    calx_state = CALX_FAIL;
    return;
  }

  /* Флаги защит не должны меняться во время прогона. */
  if ((calx_state == CALX_CHECK || calx_state == CALX_WAIT ||
       calx_state == CALX_COLLECT || calx_state == CALX_FIT ||
       calx_state == CALX_HOLD) &&
      (thermal_enable != calx_snap[0] || max_enable != calx_snap[1] ||
       hw_enable != calx_snap[2] || torque_limit != calx_snap[3]))
  {
    calx_fail = 8u;
    calx_state = CALX_FAIL;
    return;
  }

  /* Ток-лимит и напряжение входят в U и в достижимость точек. */
  if ((calx_state == CALX_CHECK || calx_state == CALX_WAIT ||
       calx_state == CALX_COLLECT || calx_state == CALX_FIT ||
       calx_state == CALX_HOLD) &&
      (current_limit_set != calx_snap_cl || line_voltage != calx_snap_uv))
  {
    calx_fail = 10u;
    calx_state = CALX_FAIL;
    return;
  }

  switch (calx_state)
  {
    case CALX_CHECK:
      if ((HAL_GetTick() - calx_t0) > CAL_TMO_MS) { calx_fail = 3u; calx_state = CALX_FAIL; break; }
      if (!mc_inverter_on || mc_trip != TRIP_NONE || calx_stop_seen || calx_trip_seen)
      { calx_fail = 1u; calx_state = CALX_FAIL; break; }
      if (spd_src != 0u) { calx_fail = 2u; calx_state = CALX_FAIL; break; }  /* нужен энкодер */
      if (mc_rpm_enc < 500) break;                           /* ждём оборотов */
      calx_state = CALX_WAIT;
      calx_t0 = HAL_GetTick();
      break;

    case CALX_WAIT:
    case CALX_COLLECT:
    {
      if ((HAL_GetTick() - calx_t0) > CAL_TMO_MS) { calx_fail = 3u; calx_state = CALX_FAIL; break; }
      if (cal_seq == calx_last_seq) break;   /* это окно уже смотрели */
      calx_last_seq = cal_seq;
      {
        int32_t i_ma = (cal_i * 1000) / I_CNT_PER_A;   /* среднее за окно */
        int32_t tgt  = (int32_t)calx_i_ma[calx_idx];
        float i_a = (float)cal_i / (float)I_CNT_PER_A;
        float e_v = (float)cal_u / 10.0f - est_r_ohm * i_a;
        float w   = (float)cal_w;
        /* Окна точки должны идти подряд: невалидное окно обнуляет набор. */
        if (!cal_st)
        {
          /* Провал оборотов: окно пропускаем, серию не сбрасываем.
             Дрейф средних U/I — режим изменился, серию начинаем заново. */
          if (cal_drift) { calx_wins = 0u; calx_se = 0.0f; calx_sw = 0.0f; }
          break;
        }
        if (e_v <= 0.0f || w < 500.0f)
        {
          calx_wins = 0u;
          calx_se = 0.0f;
          calx_sw = 0.0f;
          break;
        }
        /* Ток вне нормированного окна: AT сама подстраивает обороты.
           Шаг пропорционален отклонению (дальше — крупнее, не более
           CAL_AT_STEP_MAX). Направление подтверждаем CAL_AT_STICK окон
           подряд: пока знак отклонения скачет у границы допуска,
           задатчик стоит (иначе — «охота» и таймаут). */
        {
          int32_t tol = calx_tol_ma(tgt);
          if (i_ma < tgt - tol || i_ma > tgt + tol)
          {
            int8_t  dir = (i_ma < tgt) ? -1 : +1;   /* мало тока — ниже обороты */
            int32_t dev = (i_ma < tgt) ? (tgt - tol - i_ma) : (i_ma - tgt - tol);
            int32_t step = dev / 8;                  /* грубая пропорция */
            if (step < CAL_AT_STEP_RPM) step = CAL_AT_STEP_RPM;
            if (step > CAL_AT_STEP_MAX) step = CAL_AT_STEP_MAX;
            /* Упор в нижнюю границу, а ток всё ниже точки — точка
               недостижима на этих оборотах: не ждём 60 с таймаута. */
            if (dir < 0 && mc_rpm_set <= (int32_t)CAL_AT_RPM_MIN)
            {
              if (++calx_at_lowwin >= CAL_AT_STALL_WINS)
              { calx_fail = 11u; calx_state = CALX_FAIL; break; }
            }
            else calx_at_lowwin = 0u;
            if (dir != calx_at_dir) { calx_at_dir = dir; calx_at_stick = 1u; }
            else if (calx_at_stick < 255u) calx_at_stick++;
            if (calx_at_stick >= CAL_AT_STICK)
              calx_nudge_rpm((int32_t)dir * step);
            calx_wins = 0u;
            calx_se = 0.0f;
            calx_sw = 0.0f;
            break;
          }
        }
        /* Скорость между окнами серии не должна уползать: оператор мог
           тронуть ручку. Дрейф больше 30 об/мин — начинаем серию заново. */
        if (calx_wins == 0u) calx_w0 = w;
        else if (w > calx_w0 + 50.0f || w < calx_w0 - 50.0f)
        {
          calx_wins = 0u;
          calx_se = 0.0f;
          calx_sw = 0.0f;
          calx_w0 = w;
          break;
        }
        calx_se += e_v * w;
        calx_sw += w * w;
        if (++calx_wins >= CAL_WINS)
        {
          calx_k_uv[calx_idx] = (int32_t)((calx_se / calx_sw) * 1000000.0f + 0.5f);
          calx_wins = 0u;
          calx_se = 0.0f;
          calx_sw = 0.0f;
          calx_idx++;
          calx_state = (calx_idx >= CAL_NFIT) ? CALX_FIT : CALX_WAIT;
          calx_t0 = HAL_GetTick();
        }
      }
      break;
    }

    case CALX_FIT:
    {
      uint8_t ok = 1u;
      for (uint32_t i = 0; i < CAL_NFIT; i++)
        if (calx_k_uv[i] < CAL_K_MIN_UV || calx_k_uv[i] > CAL_K_MAX_UV) ok = 0u;
      /* Форма: k не должна падать больше чем на CAL_K_MONO_PCT к соседней
         точке. Резкий спад — признак шумной точки, а не физики. */
      for (uint32_t i = 1u; i < CAL_NFIT; i++)
        if (calx_k_uv[i] < calx_k_uv[i - 1u] -
            calx_k_uv[i - 1u] * CAL_K_MONO_PCT / 100) ok = 0u;
      if (!ok) { calx_fail = 4u; calx_state = CALX_FAIL; break; }
      calx_idx = CAL_NFIT;
      calx_state = CALX_HOLD;
      calx_t0 = HAL_GetTick();
      break;
    }

    case CALX_HOLD:
    {
      if ((HAL_GetTick() - calx_t0) > CAL_TMO_MS) { calx_fail = 3u; calx_state = CALX_FAIL; break; }
      if (cal_seq == calx_last_seq) break;   /* это окно уже смотрели */
      calx_last_seq = cal_seq;
      {
        int32_t i_ma = (cal_i * 1000) / I_CNT_PER_A;   /* среднее за окно */
        int32_t tgt  = (int32_t)calx_i_ma[calx_idx];
        float i_a = (float)cal_i / (float)I_CNT_PER_A;
        float e_v = (float)cal_u / 10.0f - est_r_ohm * i_a;
        float w   = (float)cal_w;
        float k   = calx_k_cand(i_a);
        if (!cal_st)
        {
          /* Провал оборотов в контрольной точке — окно пропускаем. */
          if (cal_drift)
          {
            calx_hwins = 0u;
            calx_hsum = 0u;
            calx_hmax[calx_idx - CAL_NFIT] = 0u;
          }
          break;
        }
        if (i_ma < tgt - calx_tol_ma(tgt) || i_ma > tgt + calx_tol_ma(tgt) ||
            e_v <= 0.0f || k < 1e-5f || w < 500.0f)
        {
          calx_hwins = 0u;
          calx_hsum = 0u;
          calx_hmax[calx_idx - CAL_NFIT] = 0u;   /* максимум — только по серии */
          break;
        }
        /* Контрольные окна — та же проверка дрейфа скорости. */
        if (calx_hwins == 0u) calx_hw0 = w;
        else if (w > calx_hw0 + 50.0f || w < calx_hw0 - 50.0f)
        {
          calx_hwins = 0u;
          calx_hsum = 0u;
          calx_hmax[calx_idx - CAL_NFIT] = 0u;
          calx_hw0 = w;
          break;
        }
        {
          float pred = e_v / k;
          int32_t err = (int32_t)((pred > w ? pred - w : w - pred) * 1000.0f / w);
          uint8_t e8 = (uint8_t)(err > 255 ? 255 : err);
          calx_hwins++;
          calx_hsum += e8;
          if (e8 > calx_hmax[calx_idx - CAL_NFIT])
            calx_hmax[calx_idx - CAL_NFIT] = e8;
        }
        if (calx_hwins >= CAL_WINS)
        {
          calx_err_pm[calx_idx - CAL_NFIT] = (uint8_t)(calx_hsum / CAL_WINS);
          calx_hwins = 0u;
          calx_hsum = 0u;
          calx_idx++;
          calx_t0 = HAL_GetTick();
          if (calx_idx >= CAL_NPTS)
          {
            /* Средняя и максимум по каждой контрольной точке: одно удачное
               окно не должно давать PASS при плохом другом. */
            calx_pass = (calx_err_pm[0] <= CAL_ERR_MAX_PM &&
                         calx_err_pm[1] <= CAL_ERR_MAX_PM &&
                         calx_hmax[0]   <= CAL_ERR_MAX_PM &&
                         calx_hmax[1]   <= CAL_ERR_MAX_PM) ? 1u : 0u;
            if (!calx_pass) calx_fail = 5u;
            if (calx_pass) { calx_use_model(); calx_bak_ok = 0u; }
            calx_rpm_restore();
            calx_state = calx_pass ? CALX_DONE : CALX_FAIL;
          }
        }
      }
      break;
    }

    default:
      break;
  }

  /* Неудачный прогон не должен оставлять в RAM нулевую таблицу kФ. */
  if (calx_bak_ok && (calx_state == CALX_FAIL || calx_state == CALX_OFF))
  {
    calx_model_restore();
    calx_rpm_restore();
  }
}

uint8_t mc_cal_busy(void)
{
  /* Ожидающий запрос AT тоже «занят»: иначе RS и правки параметров
     проходят в окне между командой и стартом автомата. */
  return (mc_cal_start_req || calx_state == CALX_CHECK ||
          calx_state == CALX_WAIT || calx_state == CALX_COLLECT ||
          calx_state == CALX_FIT || calx_state == CALX_HOLD) ? 1u : 0u;
}

/* --- Оценщик оборотов без датчика -------------------------------------
   Модель снята на стенде против энкодера: U = I*R + kФ(I)*w,
   R = 6.0 Ом (est_r_ohm объявлен выше — им пользуется и автомат пуска),
   kФ — таблица по току с линейной интерполяцией.
   Ниже EST_I_MIN поток мал, деление шумит — но это верно только пока мала
   ЭДС. На оборотах (ЭДС больше вольта) оценка держится и при малом токе:
   иначе на холостом ходу SP1 теряет обратную связь и мотает интегратор
   (лог 15-17-00: 1290 об/мин, 0.34 А → west=0, затем выброс до 1750).
   EST_E_MIN ≈ 1 В соответствует ~300 об/мин. */
#define EST_I_MIN   0.35f
#define EST_E_MIN   1.0f

/* Шумы одномерного фильтра Калмана, (об/мин)^2. Q — насколько быстро
   обороты могут измениться за такт, R — насколько шумно измерение.
   Больше Q — фильтр быстрее и злее, больше R — глаже и медленнее. */
#define KAL_Q       10.0f
#define KAL_R       40000.0f

/* Механика для предсказания: инерция из разгона 29.11 и вязкое трение
   из свободного хода (0.078 Н·м на 6500 об/мин). */
#define EST_USE_KALMAN 0          /* 0 - проверенное деление с EMA, 1 - фильтр Калмана */
#define EST_USE_MECH 0            /* предсказание по механике: пока выключено, инерция не подтверждена */
#define EST_J       0.0002f
#define EST_C_FRIC  0.000115f

/* --- Окно стабильности автоподстройки -------------------------------------
   Коррекция kФ разрешена только после того, как эталон отработал окно
   ровно: 45 вызовов оценщика подряд при 225 Гц — это 200 мс, за которые
   обороты не сдвинулись больше чем на 10 об/мин за вызов. Одиночный выброс
   энкодера, разгон или наброс нагрузки обнуляют est_stable_cnt, поэтому
   подстройка больше не реагирует на переходные процессы.
   Коэффициент 0.008 при окне 200 мс (5 коррекций в секунду) даёт ту же
   скорость сходимости, что и 0.004 при 10 Гц, — порядка 25 с. */
#define EST_TUNE_W_MIN      1500     /* ниже этих оборотов модель не эталонируем */
#define EST_TUNE_I_MIN      0.45f    /* и ниже этого тока — тоже                  */
#define EST_TUNE_STABLE_N   45u      /* длина окна стабильности, вызовов           */
#define EST_TUNE_STABLE_RPM 10       /* шаг эталона за вызов, об/мин               */
#define EST_TUNE_SPAN_RPM   40       /* размах эталона за всё окно, об/мин:        */
                                     /* 200 мс при 40 об/мин — это дрейф 200 об/мин/с,
                                        разгон быстрее считаем переходным процессом */
#define EST_TUNE_GAIN       0.008f   /* шаг коррекции est_scale за окно            */

/* --- EMA оценщика --------------------------------------------------------
   Задаётся не коэффициентом, а ПОСТОЯННОЙ ВРЕМЕНИ в секундах: рабочий шаг
   оценщика меняется командой SL, и жёстко прошитый alpha при смене SL
   перестал бы соответствовать заявленному сглаживанию. Внутри est_rpm
   коэффициент считается от фактического шага:
       alpha = dt / (tau + dt)
   где dt — тот самый est_dt_s, что передан из контура.
   Рабочий пресет — EST_EMA_TAU (tau 0.355 с): при 225 Гц это ровно 1/80,
   проверено на стенде. Остальные — для сравнения по записям.
   ВНИМАНИЕ: tau 10 мс при 225 Гц — практически без фильтра (2.25 вызова на
   постоянную), оценка на ШИМ шумит на сотни оборотов; только для опытов. */
#define EST_EMA_35MS   0.035f        /* tau, с */
#define EST_EMA_20MS   0.020f
#define EST_EMA_10MS   0.010f
#define EST_EMA_1_80   0.355f        /* 1/80 при 225 Гц — рабочий, проверен */
#define EST_EMA_TAU    EST_EMA_1_80

/* Постоянные времени фильтров оценщика, мс. Разделены по напряжению и току:
   на переходных ток меняется быстрее, и запаздывание I·R портит оценку
   сильнее, чем запаздывание U. Меняются командами EU/EI (только RAM, без
   записи в конфиг) — чтобы подбирать сглаживание без перепрошивки.
   355 мс по умолчанию — прежнее проверенное поведение: пока команды не
   поданы, прошивка считает ровно как usens5. */
volatile uint16_t est_tau_u_ms = 355u;   /* EU */
volatile uint16_t est_tau_i_ms = 355u;   /* EI */

/* Вес датчика в слиянии (0…1) — для телеметрии. */
volatile float mc_w_sensor = 0.0f;

/* Токи 0.55..2.40 А; крайние точки — продолжение линейного участка
   (ниже 0.55 kФ ~ 0.0176*I, выше 2.14 — то же с насыщением). */
static const float est_i_tab[] = { 0.55f, 0.66f, 0.93f, 1.21f, 1.51f, 1.81f, 2.14f, 2.40f };
static const float est_k_tab[] = { 0.0097f, 0.0117f, 0.0161f, 0.0207f, 0.0250f, 0.0291f, 0.0328f, 0.0368f };


/* На выбеге est_rpm не вызывается, и U-фильтр «замерзает» на последнем
   значении. Редкие импульсы скважности (0.1–0.8 %) снова считали обороты
   по старому U и поднимали оценку. Гасим фильтры на выбеге с tau ≈ 0.35 с. */
static void est_u_decay(void)
{
  /* tau из EU/EI: коэффициент не привязан к частоте контура. */
  float tu = (float)(est_tau_u_ms ? est_tau_u_ms : 355u) / 1000.0f;
  float ti = (float)(est_tau_i_ms ? est_tau_i_ms : 355u) / 1000.0f;
  float a  = est_dt_s / (tu + est_dt_s);
  float b  = est_dt_s / (ti + est_dt_s);
  if (a < 0.001f) a = 0.001f;
  if (a > 0.5f)   a = 0.5f;
  if (b < 0.001f) b = 0.001f;
  if (b > 0.5f)   b = 0.5f;
  est_u_f -= est_u_f * a;
  est_i_f -= est_i_f * b;
}

/* Сброс фильтров напряжения/тока оценщика при старте со стоянки: старые
   U и I не должны дать ложную оценку оборотов на первом такте. */
static void est_reset(void)
{
  est_u_f = 0.0f;
  est_i_f = 0.0f;
}

/* Поправка модели по энкодеру. Пока датчик жив, модель подстраивается под
   него: накапливает относительную ошибку и медленно (десятки секунд) правит
   kФ. Так уходят любые постоянные сдвиги — нагрев обмотки, реальное
   напряжение шины вместо расчётных 320 В, неточность таблицы. Если датчик
   откажет, останется уже подогнанная модель, а не «сырая». */
static float est_scale = 1.0f;
static int32_t est_prev = 0;

static float est_kphi(float i)
{
  /* После автонастройки таблица берётся из 5-точечной модели; до неё —
     заводская таблица из 8 точек. Форма кривой та же: V/(об/мин).
     MT0 принудительно возвращает заводскую — для честного сравнения
     с прошивкой без автонастройки. */
  if (calx_model_ok && mc_model_tab_sel)
  {
    if (i <= (float)calx_mi[0] / 1000.0f)
      return calx_mk[0] * (i / ((float)calx_mi[0] / 1000.0f));
    for (uint32_t k = 1u; k < CAL_NFIT; k++)
    {
      float ik = (float)calx_mi[k] / 1000.0f;
      if (i <= ik)
      {
        float ip = (float)calx_mi[k - 1u] / 1000.0f;
        return calx_mk[k - 1u] + (calx_mk[k] - calx_mk[k - 1u]) *
               (i - ip) / (ik - ip);
      }
    }
    return calx_mk[CAL_NFIT - 1u];
  }

  const uint32_t n = sizeof(est_i_tab) / sizeof(est_i_tab[0]);
  if (i <= est_i_tab[0])
    return (est_i_tab[0] > 0.0f) ? est_k_tab[0] * (i / est_i_tab[0]) : 0.0f;
  for (uint32_t k = 1u; k < n; k++)
    if (i <= est_i_tab[k])
      return est_k_tab[k - 1u] + (est_k_tab[k] - est_k_tab[k - 1u]) *
             (i - est_i_tab[k - 1u]) / (est_i_tab[k] - est_i_tab[k - 1u]);
  return est_k_tab[n - 1u];
}

static int32_t est_rpm(int32_t u, int32_t i_cnt)
{
  /* EMA по напряжению и току: на ШИМ оба шумят, сырые значения дают
     разброс в сотни оборотов. Коэффициент считается от ФАКТИЧЕСКОГО шага
     оценщика (est_dt_s выставляет контур): при 225 Гц и tau = 0.355 с это
     ровно 1/80, а при смене SL постоянная времени остаётся той же. */
  /* Раздельные постоянные: напряжение и ток сглаживаются независимо.
     При равных tau (по умолчанию 355 мс) поведение совпадает с прежним. */
  float tau_u = (float)(est_tau_u_ms ? est_tau_u_ms : 355u) / 1000.0f;
  float tau_i = (float)(est_tau_i_ms ? est_tau_i_ms : 355u) / 1000.0f;
  float au = est_dt_s / (tau_u + est_dt_s);
  float ai = est_dt_s / (tau_i + est_dt_s);
  if (au < 0.001f) au = 0.001f;
  if (au > 0.5f)   au = 0.5f;                /* предохранитель: без фильтра нельзя */
  if (ai < 0.001f) ai = 0.001f;
  if (ai > 0.5f)   ai = 0.5f;
  est_u_f += ((float)u / 10.0f - est_u_f) * au;   /* u приходит в dV */
  est_i_f += ((float)i_cnt - est_i_f) * ai;
  float i = est_i_f / (float)I_CNT_PER_A;
  /* R обмотки растёт с температурой (медь +0.4 %/°C). Тепловая модель уже
     считает mc_r_mohm от TH_R0_MOHM; масштабируем модельный R тем же
     множителем. При 25 °C множитель = 1, поэтому без прогрева правка
     ничего не меняет. Без неё на прогретом моторе I·R занижается,
     и west на низах завышается. */
  float r_eff = r_eff_ohm();
  float e = est_u_f - r_eff * i;
  if (e <= 0.0f) return 0;
  /* Малый ток — не помеха, если ЭДС уже заметна: на оборотах kФ·w >> I·R.
     Ноль отдаём только когда нет ни тока, ни ЭДС (низкие обороты/стоя). */
  if (i < EST_I_MIN && e < EST_E_MIN) return 0;
  float k = est_kphi(i) * est_scale;
  /* MT0: заводская таблица с масштабом 0.900, как в рабочей прошивке.
     est_scale при этом остаётся свободным множителем адаптации. */
  if (mc_model_tab_sel == 0u) k *= 0.9f;
  if (k < 1e-5f) return 0;
  /* --- Одномерный фильтр Калмана по оборотам ----------------------------
     Измерение — то же, что считали раньше: z = E/kФ. Предсказание пока
     простейшее («скорость сама по себе не прыгает», случайное блуждание),
     потому что момент инерции J ещё не измерен. Усиление K считается само:
     когда расхождение большое (реальный разгон), фильтр открывается и
     верит измерению; когда мелкий шум — закрывается и сглаживает.
     После опыта на инерцию сюда добавится механическое предсказание
     w += (T(I) - Tтр)·dt/J — это и будет полноценный Калман. */
#if EST_USE_KALMAN
  static float kal_w = 0.0f;
  static float kal_p = 0.0f;
  static uint8_t kal_init = 0u;
  if (!kal_init) { kal_w = e / k; kal_p = KAL_R; kal_init = 1u; }
  /* Механическое предсказание: w += (T(I) - Tтр)/J * dt. Момент берём по
     измеренному току, трение — вязкое. Это и отличает Калман от сглаживания:
     фильтр знает, что при росте тока скорость ДОЛЖНА расти, и не считает
     это выбросом. */
  {
    float t_em = est_kphi(i) * i * 9.5493f;
    float t_fr = EST_C_FRIC * kal_w * 0.10472f;
    if (EST_USE_MECH) kal_w += (t_em - t_fr) / EST_J * est_dt_s * 9.5493f;   /* рад/с -> об/мин */
    if (kal_w < 0.0f) kal_w = 0.0f;
  }
  kal_p += KAL_Q;                          /* предсказание: неопределённость растёт */
  float kk = kal_p / (kal_p + KAL_R);      /* усиление */
  kal_w += kk * ((e / k) - kal_w);
  kal_p *= (1.0f - kk);
  if (kal_w < 0.0f) kal_w = 0.0f;
  if (kal_w > (float)(2 * RPM_MAX)) kal_w = (float)(2 * RPM_MAX);
  int32_t w = (int32_t)kal_w;
#else
  /* Клип оценки: при малом kФ деление e/k даёт нефизичный заброс. */
  float wf = e / k;
  if (wf < 0.0f) wf = 0.0f;
  if (wf > (float)(2 * RPM_MAX)) wf = (float)(2 * RPM_MAX);
  int32_t w = (int32_t)wf;
#endif
  est_z_rpm = w;

  /* --- подстройка по энкодеру ------------------------------------------
     Эталон — только независимая цепочка от энкодера (mc_rpm_enc), иначе
     модель в режиме «модель» учится у самой себя.
     Стабильность — ОКНО в 45 вызовов (200 мс при 225 Гц), и внутри окна
     контролируются ДВЕ величины:
       dw   — шаг эталона между соседними вызовами (< 10 об/мин): отсекает
              одиночный выброс энкодера;
       span — размах эталона за всё окно (< 40 об/мин): отсекает медленный
              разгон. Одного dw для этого мало: при разгоне 1000 об/мин/с
              шаг между вызовами всего ~4.4 об/мин, все 45 проверок пройдут,
              а за окно скорость уйдёт на ~200 об/мин. Раньше подстройка
              училась на таких участках и уводила kФ.
     Любое нарушение обнуляет счётчик, окно начинается заново с текущего
     отсчёта. После коррекции счётчик тоже обнуляется. */
  /* MF1 морозит est_scale и в SP0: в SP0 модель не управляет, а адаптация
     на разгонах/набросах уводила ksc к 1.041–1.045. */
  if (!mc_model_freeze_scale && spd_src != 1u)
  {
    static uint16_t est_stable_cnt = 0;
    static int32_t  est_win_min = 0, est_win_max = 0;
    int32_t ref = mc_rpm_enc;
    int32_t dw  = ref - est_prev;
    if (dw < 0) dw = -dw;

    if (ref <= EST_TUNE_W_MIN || i <= EST_TUNE_I_MIN || dw >= EST_TUNE_STABLE_RPM)
    {
      est_stable_cnt = 0u;                 /* окно порвано */
    }
    else if (est_stable_cnt == 0u)
    {
      est_win_min = est_win_max = ref;     /* начало окна */
      est_stable_cnt = 1u;
    }
    else
    {
      if (ref < est_win_min) est_win_min = ref;
      if (ref > est_win_max) est_win_max = ref;

      if ((est_win_max - est_win_min) > EST_TUNE_SPAN_RPM)
      {
        est_stable_cnt = 0u;               /* разъехались — окно с нуля */
      }
      else if (++est_stable_cnt >= EST_TUNE_STABLE_N)
      {
        float err = ((float)w - (float)ref) / (float)ref;
        if (err > -0.25f && err < 0.25f)
        {
          est_scale += err * EST_TUNE_GAIN;
          if (est_scale < 0.90f) est_scale = 0.90f;
          if (est_scale > 1.10f) est_scale = 1.10f;
        }
        /* Окно отработано — следующая коррекция только после нового окна */
        est_stable_cnt = 0u;
      }
    }

    est_prev = ref;
  }
  return w;
}

/* Счётчики канала телеметрии: сформировано кадров, ушло по USB, потеряно
   из-за занятого USB (CDC BUSY). В журнале это поля tfr/uok/ubs. */
static uint32_t telem_frames = 0u;
static uint32_t usb_tx_ok     = 0u;
static uint32_t usb_busy      = 0u;
static uint32_t telem_fmt_over = 0u;   /* кадр не поместился в sbuf[1024] */

/* Кадр быстрого следа: 72 отсчёта по 5 полей, двумя частями по 36.
   Порядок хронологический, начало — за FAST_PRE до триггерного отсчёта.
   fs — номер следа, панель по нему склеивает части и отбрасывает повторы. */
static int fast_build(char *b, int cap, uint8_t part)
{
  const int half = (int)(FAST_N / 2u);
  int start = (int)fast_trig - (int)FAST_PRE;
  while (start < 0) start += (int)FAST_SLOTS;

  int n = snprintf(b, (size_t)cap,
                   "{\"ftn\":%u,\"ftp\":%u,\"fs\":%u,\"%s\":[",
                   (unsigned)FAST_N, (unsigned)FAST_PRE, (unsigned)fast_seq,
                   (part ? "ftb" : "fta"));
  if (n < 0 || n >= cap) return -1;

  for (int k = 0; k < half; k++)
  {
    int idx = (start + (int)part * half + k) % (int)FAST_SLOTS;
    int m = snprintf(b + n, (size_t)(cap - n),
                     "%s[%d,%d,%d,%d,%d]",
                     (k ? "," : ""),
                     (int)fast_trace[idx][0], (int)fast_trace[idx][1],
                     (int)fast_trace[idx][2], (int)fast_trace[idx][3],
                     (int)fast_trace[idx][4]);
    if (m < 0 || n + m >= cap) return -1;
    n += m;
  }

  {
    int m = snprintf(b + n, (size_t)(cap - n), "]}\r\n");
    if (m < 0 || n + m >= cap) return -1;
    n += m;
  }
  return n;
}
static void telemetry(void)
{
  mc_rms = (uint32_t)sqrtf((float)mc_rms_sq);
  thermal_tick();   /* раз в 100 мс — тепловая оценка обмотки */

  /* Снимок диагностики датчика за прошедшее окно. Средние и СКО — в
     отсчётах АЦП (1 отсчёт ≈ 0.135 В на клеммах). Окно обнуляется. */
  if (u_diag.n > 0u)
  {
    uint32_t nn = u_diag.n;
    u_diag_d = (int32_t)(u_diag.sd  / (int64_t)nn);
    u_diag_c = (int32_t)(u_diag.scm / (int64_t)nn);
    int64_t vd = u_diag.sd2  / (int64_t)nn - (int64_t)u_diag_d * u_diag_d;
    int64_t vc = u_diag.scm2 / (int64_t)nn - (int64_t)u_diag_c * u_diag_c;
    if (vd < 0) vd = 0;
    if (vc < 0) vc = 0;
    u_diag_ds = (int32_t)isqrt64((uint64_t)vd);
    u_diag_cs = (int32_t)isqrt64((uint64_t)vc);
    u_diag_n  = nn;
    u_diag_j  = u_diag.jumps;
    u_diag_s  = u_diag.sat;
    u_diag_cj = u_diag.cm_jumps;
    memset(&u_diag, 0, sizeof(u_diag));
  }

  /* Калибровка не должна зависеть от формата кадра и от выгрузок зон/лога:
     окно и автомат считаются всегда, до ветки json_mode. */
  {
    /* AT должен брать напряжение тем же источником, что и модель SP1:
       измеренным (если датчик доверенный), иначе расчётным. Иначе kФ из AT
       и модель в работе согласуются по разным шинам.
       Отрицательный выброс (рекуперация/звон) не складываем по модулю —
       такой блок пропускаем, иначе он сместит среднее окна. */
    uint8_t  cal_ok = 1u;
    uint32_t cal_mv;
    if (u_valid)
    {
      /* Та же шкала, что и у модели: измеренные вольты через UK. Без этого
         AT калибровал kФ по сырому датчику, а модель работала по
         масштабированному — расхождение в UK раз и разгон. */
      int32_t uu = u_meas_scaled_dv();
      if (uu > 0) cal_mv = (uint32_t)uu;
      else        { cal_mv = 0u; cal_ok = 0u; }
    }
    else
    {
      cal_mv = (uint32_t)calc_u_dv(mc_duty, mc_i_meas);
    }
    /* Источник напряжения передаём в окно: если он сменился ВНУТРИ окна,
       средние окна помечаются непригодными (cal_accum → cal_st = 0).
       Так AT не смешает шкалы «датчик ×UK» и «формула». */
    int32_t  cal_iv = (mc_i_meas < 0) ? -mc_i_meas : mc_i_meas;
    if (cal_ok) cal_accum(cal_mv, (uint32_t)cal_iv, mc_rpm_meas, u_valid ? 1u : 0u);
    calx_step();
  }

  if (json_mode)
  {
    /* Быстрый след срыва: 20 тиков телеметрии, но кадр ft идёт через один —
       обычная телеметрия продолжает идти, и панель не теряет связь. Пауза
       fast_cool (30 тиков ≈ 3 с) не даёт повторным срабатываниям в цикле
       duty→0 запускать след непрерывно. Кольцо заморожено с готовности. */
    if (fast_cool) fast_cool--;
    if (mc_fast_dump_req && fast_fill == 0u)
    {
      mc_fast_dump_req = 0u;
      if (!fast_ready)
      {
        /* Ручной запрос без триггера: фиксируем последние 28 отсчётов. */
        fast_trig = (uint8_t)((fast_pos + FAST_SLOTS - FAST_N + FAST_PRE) % FAST_SLOTS);
        fast_ready = 1u;
        fast_seq++;
        fast_phase = 0u;
      }
      fast_hold = 24u;
      fast_cool = 30u;
    }
    if (fast_ready && fast_hold == 0u) { fast_hold = 24u; fast_cool = 30u; fast_phase = 0u; }
    if (fast_hold)
    {
      /* Цикл из 4 тиков: A, обычный, B, обычный. Одна посылка на тик —
         иначе ft + обычный кадр подряд перегружают UART 230400, и ftb
         успевает перезаписаться обычным кадром до опроса панели. */
      uint8_t phase   = (uint8_t)(fast_phase++ & 3u);
      uint8_t send_ft = (phase == 0u || phase == 2u) ? 1u : 0u;

      if (send_ft)
      {
        uint8_t fcur = jsel;
        int flen = fast_build(sbuf[fcur], (int)sizeof(sbuf[0]), (phase == 2u) ? 1u : 0u);
        if (flen > 0 && flen < (int)sizeof(sbuf[0]))
        {
          if (CDC_Transmit_FS((uint8_t *)sbuf[fcur], (uint16_t)flen) == USBD_OK)
            jsel ^= 1u;
          mc_wifi_send(sbuf[fcur], (uint16_t)flen);
        }
      }
      if (--fast_hold == 0u) { fast_ready = 0u; fast_drop = 0u; fast_zero = 0u; }
      if (send_ft) return;
      /* тики 1 и 3 — ниже уходит обычный кадр, связь не рвётся */
    }

    /* Снимок защёлки перелёта: короткий кадр lt, 6 повторов через тик
       (как след срыва, но без паузы). На контур не влияет. */
    if (lat_hold)
    {
      uint8_t send_lt = (uint8_t)(lat_hold & 1u);
      lat_hold--;
      if (send_lt)
      {
        uint8_t lcur = jsel;
        int llen = snprintf(sbuf[lcur], sizeof(sbuf[lcur]),
          "{\"lt\":[%ld,%ld,%ld,%ld],\"lcn\":%u}\r\n",
          (long)lat_set, (long)lat_meas, (long)lat_dmeas, (long)lat_trip,
          (unsigned)lat_count);
        if (llen > 0 && llen < (int)sizeof(sbuf[lcur]))
        {
          if (CDC_Transmit_FS((uint8_t *)sbuf[lcur], (uint16_t)llen) == USBD_OK)
            jsel ^= 1u;
          mc_wifi_send(sbuf[lcur], (uint16_t)llen);
        }
        return;
      }
    }

    if (mc_zone_dump_req) { zones_dump(); return; }
    if (mc_trip_log_req)  { trip_log_dump(); return; }

    if (mc_hunt_dump_req)
    {
      mc_hunt_dump_req = 0u;
      uint8_t hcur = jsel;
      int hlen = snprintf(sbuf[hcur], sizeof(sbuf[hcur]),
        "{\"hg\":[%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu],"
        "\"save\":%u,\"crc\":%lu}\r\n",
        (unsigned long)HCFG(0), (unsigned long)HCFG(1), (unsigned long)HCFG(2),
        (unsigned long)HCFG(3), (unsigned long)HCFG(4), (unsigned long)HCFG(5),
        (unsigned long)HCFG(6), (unsigned long)HCFG(7), (unsigned long)HCFG(8),
        (unsigned long)HCFG(9), (unsigned long)HCFG(10), (unsigned long)HCFG(11),
        (unsigned long)HCFG(12), (unsigned long)HCFG(13), (unsigned long)HCFG(14),
        (unsigned long)HCFG(15), (unsigned long)HCFG(16), (unsigned long)HCFG(17),
        (unsigned long)HCFG(18), (unsigned long)HCFG(19), (unsigned long)HCFG(20),
        (unsigned long)HCFG(21),
        (unsigned)mc_cfg_save_out, (unsigned long)mc_cfg_save_crc);
      if (hlen > 0 && hlen < (int)sizeof(sbuf[hcur]))
      {
        if (CDC_Transmit_FS((uint8_t *)sbuf[hcur], (uint16_t)hlen) == USBD_OK)
          jsel ^= 1u;
        mc_wifi_send(sbuf[hcur], (uint16_t)hlen);
      }
      return;
    }

    /* Кадр текущих параметров модели (по запросу CF): панель сверяет
       ползунки с прошивкой, а не доверяет своему состоянию. */
    if (mc_cfg_dump_req)
    {
      mc_cfg_dump_req = 0u;
      uint8_t ccur = jsel;
      int clen = snprintf(sbuf[ccur], sizeof(sbuf[ccur]),
        "{\"cfg\":{\"eu\":%u,\"ei\":%u,\"uk\":%lu,\"uh\":%ld,\"cl\":%lu,\"ed\":%u,\"mt\":%u,\"uo\":%u,\"hv\":%u}}\r\n",
        (unsigned)(est_tau_u_ms ? est_tau_u_ms : 355u),
        (unsigned)(est_tau_i_ms ? est_tau_i_ms : 355u),
        (unsigned long)u_scale_pm, (long)u_hi_dv,
        (unsigned long)current_limit_set,
        (unsigned)mc_coast_fast, (unsigned)mc_model_tab_sel,
        (unsigned)mc_u_force_calc, (unsigned)sp1_hunt_enable);
      if (clen > 0 && clen < (int)sizeof(sbuf[ccur]))
      {
        if (CDC_Transmit_FS((uint8_t *)sbuf[ccur], (uint16_t)clen) == USBD_OK)
          jsel ^= 1u;
        mc_wifi_send(sbuf[ccur], (uint16_t)clen);
      }
      return;
    }

    /* ИСПРАВЛЕН РАСЧЁТ НАПРЯЖЕНИЯ. Было: duty*UV*141/PWM_ARR/100 — но duty
       хранится в ПРОМИЛЛЕ, а делили на ARR=2400. При 90 % выходило ~121 В
       вместо ~292 В. Правильный делитель — 1000. */
    /* mv — расчёт по duty (duty·UV·1.41), не измерение клемм; измеренное
       среднее с датчика — поле umv. */
    uint32_t motor_v = (uint32_t)(calc_u_dv(mc_duty, mc_i_meas) / 10);

    /* Стек: проход по килобайту в каждом кадре не нужен — пересчитываем
       не чаще раза в секунду, между кадрами отдаём запомненное. */
    static uint32_t stk_cache = 0u, stk_last_us = 0u;
    if ((mc_us() - stk_last_us) >= 1000000u)
    {
      stk_last_us = mc_us();
      stk_cache  = mc_stack_used();
    }
    uint32_t stack_now = stk_cache;

    int32_t west;
    {
      west = mc_rpm_est;      /* считается в контуре, здесь только читаем */
    }


    uint16_t hunt_recent = 0u;
    for (uint16_t k = 0u; k < sp1_hunt_t_count; k++)
      if ((uint32_t)(HAL_GetTick() - sp1_hunt_t[k]) <
          HCFG(SP1_HCFG_RESTART_WINDOW_MS))
        hunt_recent++;
    uint16_t hunt_lim = (uint16_t)HCFG(SP1_HCFG_RESTART_LIMIT);
    uint16_t hunt_left = (hunt_recent < hunt_lim) ? (uint16_t)(hunt_lim - hunt_recent) : 0u;

    int len = snprintf(sbuf[jsel], sizeof(sbuf[jsel]),
      "{\"cur\":%ld,\"rms\":%lu,\"pot\":%lu,\"tqp\":%lu,\"rpm\":%ld,\"rpm_set\":%ld,\"renc\":%ld,\"eq\":%u,"
      "\"limit\":%lu,\"auto\":%u,\"rip\":%u,\"on\":%u,\"on_sw\":%u,\"ul\":%u,\"cl\":%lu,\"cls\":%lu,\"dl\":%u,"
      "\"cn\":%lu,"
      "\"fr\":%lu,\"fd\":%lu,\"sl\":%lu,"
      "\"tl\":%u,\"ss\":%lu,\"ru\":%lu,\"rd\":%lu,\"te\":%u,\"me\":%u,\"hw\":%u,\"ad\":%lu,\"vs\":%u,"
      "\"vr\":%lu,\"rlo\":%lu,\"rhi\":%lu,\"prot\":%u,\"json\":%u,\"mv\":%lu,\"uv\":%lu,"
      /* Напряжение с AMC1311: umv — мВ на клеммах, uraw — сырая разность */
      "\"umv\":%ld,\"uraw\":%ld,\"uok2\":%u,\"uval\":%u,"
      /* Напряжение в шкале модели: usv — датчик (умножен на UK), ucv — формула;
         wsv — вес датчика в слиянии, ‰; uf — сглаженное U оценщика, дВ;
         ifs — сглаженный ток, мА; nrw — сырая оценка до ограничителя. */
      "\"usv\":%ld,\"ucv\":%ld,\"wsv\":%u,\"uf\":%ld,\"ifs\":%ld,\"nrw\":%ld,"
      "\"ud\":[%ld,%lu,%ld,%lu,%lu,%lu],"
      "\"th\":%d,\"rr\":%d,\"pl\":%d,\"thp\":%d,\"thf\":%d,\"tht\":%d,\"thi\":%lu,"
      "\"ol\":%u,\"olduty\":%lu,"
      "\"tq\":%u,\"tcap\":%lu,\"tband\":%lu,\"tdz\":%lu,"
      "\"trate\":%lu,\"timax\":%lu,\"tfloor\":%lu,\"thold\":%lu,"
      "\"iref\":%ld,\"duty\":%lu,\"trip\":%u,\"kp\":%ld,\"ki\":%ld,\"kd\":%ld,"
      "\"kpu\":%ld,\"kiu\":%ld,\"kdu\":%ld,\"kpm\":%ld,\"kdm\":%ld,"
      /* Модельный профиль и база зон: без них лог не объясняет усиления */
      "\"mk\":%u,\"mi\":%u,\"md\":%u,\"bk\":%ld,\"bki\":%ld,\"bkd\":%ld,\"mcf\":%u,\"mt\":%u,"
      "\"cikp\":%ld,\"ciki\":%ld,\"ovr\":%lu,\"tfr\":%lu,\"uok\":%lu,\"ubs\":%lu,\"tfo\":%lu,\"esp\":%lu,\"eduty\":%lu,"
      "\"eg\":%lu,\"eok\":%lu,"
      "\"bst\":%u,\"bt\":%lu,"
      "\"wtx\":%lu,\"wdr\":%lu,\"wrx\":%lu,\"won\":%u,"
      "\"nc\":%u,\"nt\":%lu,\"nm\":%lu,"
      "\"tg\":%ld,\"rmp\":%ld,\"rs\":%u,\"rn\":%u,\"ht\":%u,"
      "\"uav\":%lu,\"iav\":%lu,\"wav\":%lu,\"west\":%ld,\"cut\":%u,\"dec\":%u,\"es\":%u,"
      "\"hst\":%u,\"hn\":%u,\"hr\":%u,\"hrl\":%u,\"hat\":%u,\"hph\":%u,"
      "\"ksc\":%lu,\"sp\":%u,\"sps\":%u,\"st\":%u,"
      "\"soft\":%lu,\"ecnt\":%u,\"mfw\":\"%s\",\"stall\":%u,\"stblk\":%u,\"stms\":%lu,\"sthits\":%lu,"
      "\"srsn\":%u,\"srtm\":%lu,"
      "\"swant\":%ld,\"sint\":%ld,\"wp\":%ld,\"ff\":%ld,"
      "\"cal\":%u,\"cali\":%lu,\"calpt\":%u,\"calpass\":%u,\"calwhy\":%u,\"sok\":%u}\r\n",
      (long)mc_i_meas, (unsigned long)mc_rms, (unsigned long)mc_pot_raw, (unsigned long)tq_pot_raw,
      (long)mc_rpm_meas, (long)mc_rpm_set, (long)mc_rpm_enc, (unsigned)eq_override,
      (unsigned long)current_limit, (unsigned)pid_auto, (unsigned)pid_ripple,
      (unsigned)mc_inverter_on, (unsigned)inverter_sw, (unsigned)mc_armed,
      (unsigned long)current_limit, (unsigned long)current_limit_set,
      (unsigned)duty_lim_pct, (unsigned long)cl_min_abs,
      (unsigned long)rpm_filt_shift, (unsigned long)derr_filt_shift, (unsigned long)speed_loop_div, (unsigned)torque_limit,
      (unsigned long)ss_step, (unsigned long)ramp_step_up, (unsigned long)ramp_step_down,
      (unsigned)thermal_enable, (unsigned)max_enable, (unsigned)hw_enable, (unsigned long)arm_delay_ms,
      (unsigned)rpm_virt_sw, (unsigned long)rpm_virt,
      (unsigned long)rpm_lo, (unsigned long)rpm_hi,
      (unsigned)current_prot_mode, (unsigned)json_mode,
      (unsigned long)motor_v, (unsigned long)line_voltage,
      (long)mc_u_dv * 100, (long)mc_u_raw, (unsigned)mc_u_ok, (unsigned)u_use_model,
      (long)u_meas_scaled_dv(), (long)calc_u_dv(mc_duty, mc_i_meas),
      (unsigned)(mc_w_sensor * 1000.0f + 0.5f), (long)(est_u_f * 10.0f),
      (long)(est_i_f * 1000.0f / (float)I_CNT_PER_A), (long)est_z_rpm,
      (long)u_diag_d, (unsigned long)u_diag_ds,
      (long)u_diag_c, (unsigned long)u_diag_cs, (unsigned long)u_diag_j,
      (unsigned long)u_diag_cj,
      (int)mc_temp_x10, (int)mc_r_mohm, (int)mc_p_loss,
      (int)th_pct, (int)th_hot, (int)th_eta, (unsigned long)mc_thi_pm,
      (unsigned)ol_mode, (unsigned long)ol_duty,
      (unsigned)tq_mode, (unsigned long)tq_rpm_cap, (unsigned long)tq_band,
      (unsigned long)tq_dz, (unsigned long)tq_rate, (unsigned long)tq_imax,
      (unsigned long)tq_floor, (unsigned long)tq_hold_ms,
      (long)mc_i_ref, (unsigned long)mc_duty, (unsigned)mc_trip,
      (long)pid_kp, (long)pid_ki, (long)pid_kd,
      /* задание (kp_user...) и действующие множители ripple — с ними тюнер
         показывает и «что выставили», и «что реально работает» */
      (long)kp_user, (long)ki_user, (long)kd_user,
      (long)kp_mul, (long)kd_mul,
      (unsigned)mc_model_kp_pm, (unsigned)mc_model_ki_pm, (unsigned)mc_model_kd_pm,
      (long)FROM_FX(kp_base_fx), (long)FROM_FX(ki_base_fx), (long)FROM_FX(kd_base_fx),
      (unsigned)mc_model_cfg_loaded, (unsigned)mc_model_tab_sel,
      (long)ci_kp, (long)ci_ki, (unsigned long)adc_overrun,
      (unsigned long)telem_frames, (unsigned long)usb_tx_ok, (unsigned long)usb_busy,
      (unsigned long)telem_fmt_over,
      (unsigned long)enc_spread_pct(), (unsigned long)mc_get_enc_duty(),
      (unsigned long)mc_get_enc_glitch(), (unsigned long)mc_get_enc_good(),
      (unsigned)(boost_us > 0 && boost_us < boost_time_ms * 1000u),
      (unsigned long)boost_time_ms,
      /* Диагностика Wi-Fi-моста: сколь долго канал справляется */
      (unsigned long)wifi_tx_frames, (unsigned long)wifi_tx_drops,
      (unsigned long)wifi_rx_cmds, (unsigned)mc_wifi_online(),
      (unsigned)nc_en, (unsigned long)nc_thr, (unsigned long)nc_mul,
      (long)rpm_target, (long)rpm_ramp, (unsigned)rst_src, (unsigned)rst_cnt, (unsigned)hw_cnt,
      (unsigned long)cal_u, (unsigned long)cal_i, (unsigned long)cal_w, (long)west,
      (unsigned)((spd_src == 1u && rpm_over_latch) ? 1u : 0u),
      (unsigned)sp1_coast_d_rpm_s, (unsigned)sp1_est_source,
      (unsigned)sp1_hunt_state, (unsigned)sp1_hunt_events, (unsigned)sp1_hunt_restarts,
      (unsigned)hunt_left,
      (unsigned)sp1_hunt_attempt, (unsigned)sp1_hunt_phase,
      (unsigned long)(est_scale * 1000.0f), (unsigned)spd_act, (unsigned)spd_src, (unsigned)cal_st,
      (unsigned long)soft_start, (unsigned)enc_ring_cnt, MCU_FW,
      (unsigned)sp1_stall_cond, (unsigned)sp1_stall_block,
      (unsigned long)sp1_stall_ms, (unsigned long)sp1_stall_hits,
      (unsigned)sp1_retry_reason, (unsigned long)sp1_retry_motion_ms,
      (long)sp_want, (long)sp_integral_fx,
      (long)sp_want_pid, (long)sp_ff,
      (unsigned)calx_state,
      (unsigned long)((calx_idx < CAL_NPTS) ? calx_i_ma[calx_idx] : 0u),
      (unsigned)calx_idx, (unsigned)calx_pass, (unsigned)calx_fail,
      (unsigned)calx_save_ok);

    /* Не поместился в буфер — считаем и не отправляем обрезанный кадр. */
    if (len < 0 || len >= (int)sizeof(sbuf[0])) telem_fmt_over++;

    if (len > 0 && len < (int)sizeof(sbuf[0]))
    {
      /* Запоминаем, в КАКОЙ буфер сейчас положен свежий кадр.
         Дальше jsel может переключиться (или не переключиться —
         если USB занят), но cur уже зафиксирован. */
      uint8_t cur = jsel;

      /* Двойной буфер: CDC не перезапишет кадр, пока USB передаёт прошлый.
         BUSY = кадр потерян; счётчики показывают, сколько именно. */
      telem_frames++;
      if (CDC_Transmit_FS((uint8_t *)sbuf[cur], (uint16_t)len) == USBD_OK)
      {
        usb_tx_ok++;
        jsel ^= 1u;
      }
      else
      {
        usb_busy++;
      }

      /* Тот же кадр — в Wi-Fi модуль, но реже: WIFI_PERIOD_US вместо 100 мс.
         Берём ИМЕННО cur, а не sbuf[jsel^1]: jsel переключается только
         при успешной отправке по USB, и при отключённом кабеле выражение
         jsel^1 навсегда указывало бы на старый буфер — в Wi-Fi уходил бы
         замороженный кадр с длиной от нового. Кадр КОПИРУЕТСЯ внутри
         mc_wifi_send() в отдельный tx_buf, потому что DMA читает его
         асинхронно, а sbuf через 100 мс перезапишется.
         O-кадры (осциллограф) в Wi-Fi не шлём вообще — 2.3 МБ/с туда
         не влезет ни при каких настройках. */
      static uint32_t wifi_last_us = 0;
      if ((mc_us() - wifi_last_us) >= WIFI_PERIOD_US)
      {
        wifi_last_us = mc_us();
        mc_wifi_send(sbuf[cur], (uint16_t)len);
      }
    }
  }
  else
  {
    uint8_t *b = txbuf[txsel];             /* двойной буфер */
    txsel ^= 1u;

    /* dt на канал: 4 канала x (13.5+12.5) циклов при ADCCLK 12 МГц ≈ 9 мкс.
       В исходнике стояло 23 — ось времени в осциллографе на ПК врала. */
    int len = snprintf((char *)b, 128,
      "O,0,%u,%u,%ld,%lu,%lu,%lu,%ld,%ld,%u;",
      (unsigned)ADC_HALF_SETS, 9u,
      (long)mc_i_meas, (unsigned long)mc_rms, (unsigned long)mc_peak,
      (unsigned long)mc_pot_raw, (long)mc_rpm_meas, (long)mc_rpm_set,
      (unsigned)(mc_trip != TRIP_NONE));

    if (len > 0)
    {
      memcpy(b + len, diff, ADC_HALF_SETS * 2u);
      CDC_Transmit_FS(b, (uint16_t)(len + (int)(ADC_HALF_SETS * 2u)));
    }
  }
}

/* ==========================================================================
 *  ВЫГРУЗКА ТРАССИРОВКИ КОНТУРА — ТОЛЬКО В USB CDC
 *
 *  Строки "T,..." идут ИСКЛЮЧИТЕЛЬНО в USB. В Wi-Fi мост они не уходят
 *  никогда: панель ESP разбирает непрерывный поток JSON-кадров, и посторонние
 *  строки в нём ломают разбор — панель получала битые кадры и сбрасывала
 *  соединение. Трасса нужна на стенде с кабелем, поэтому её место в CDC.
 *
 *  Вызывается из главного цикла (mc_task), по одной строке за вызов: пока
 *  USB передаёт предыдущую, CDC_Transmit_FS возвращает BUSY, и темп задаёт
 *  сам USB, а не таймер. Буферы чередуются, чтобы не перезаписать кадр,
 *  который USB ещё читает.
 *
 *  Формат строки (порядок кольца, от старых к новым):
 *    T,<индекс>,<u В>,<i 0.01А>,<w_est>,<w_enc>,<w_set>,<iref 0.01А>,<duty>;
 * ========================================================================== */
#define TRACE_LINE_MAX  64u

static void trace_dump_step(void)
{
  static char    tbuf[2][TRACE_LINE_MAX];
  static uint8_t talt = 0u;
  static uint16_t tpos = 0u;      /* сколько строк уже отдано */
  static uint16_t tstart = 0u;    /* первый по времени отсчёт */
  static uint16_t tcount = 0u;    /* сколько отсчётов было в кольце на момент TD */
  static uint8_t  trun = 0u;

  if (!mc_trace_dump_req) { trun = 0u; return; }

  if (!trun)
  {
    /* Старт выгрузки: фиксируем объём и начало. Счётчик заполненности нужен,
       потому что до первого заполнения кольца там ещё нули — без него в файл
       ушли бы 256 строк, половина из которых мусор от старта платы. */
    tcount = loop_trace_cnt;
    if (tcount == 0u) { mc_trace_dump_req = 0; trun = 0; return; }
    tstart = (uint16_t)((loop_trace_idx + LOOP_TRACE_N - tcount) % LOOP_TRACE_N);
    tpos = 0u;
    trun = 1u;
  }

  const LoopTrace_t *tr = &loop_trace[(tstart + tpos) % LOOP_TRACE_N];

  int len = snprintf(tbuf[talt], TRACE_LINE_MAX, "T,%u,%d,%d,%d,%d,%d,%d,%d,%u;\r\n",
                     (unsigned)tpos, (int)tr->u, (int)tr->i,
                     (int)tr->w_est, (int)tr->w_enc, (int)tr->w_meas,
                     (int)tr->w_set, (int)tr->iref, (unsigned)tr->duty);
  if (len <= 0 || len >= (int)TRACE_LINE_MAX) { mc_trace_dump_req = 0; trun = 0; return; }

  if (CDC_Transmit_FS((uint8_t *)tbuf[talt], (uint16_t)len) != USBD_OK)
    return;                      /* USB занят — повторим эту же строку позже */

  talt ^= 1u;

  if (++tpos >= tcount)          /* отдано всё, что было записано */
  {
    mc_trace_dump_req = 0;
    trun = 0;
  }
}

/* ==========================================================================
 *  ИНДИКАЦИЯ
 *
 *  Код неисправности читается по частоте вспышек, а счётчики качества
 *  датчиков — скользящие (обнуляются раз в секунду), поэтому одна помеха
 *  при включении больше не держит аварийную индикацию до перезагрузки.
 * ========================================================================== */
uint32_t mc_led_pattern(void)
{
  /* Светодиод показывает ТОЛЬКО аварию: частое мигание 5 Гц.
     Режимы «жив» и коды неисправностей убраны — по просьбе владельца. */
  return (mc_trip != TRIP_NONE) ? 100u : 0u;
}

/* ==========================================================================
 *  ГЛАВНАЯ ЗАДАЧА
 * ========================================================================== */
/* ==========================================================================
 *  SP1: автомат восстановления после раскачки
 *
 *  Задача: после резкого сброса нагрузки контур в SP1 может уйти в
 *  устойчивое гуляние (модель теряет связь с валом, срез и возврат тяги
 *  идут циклами). Автомат ловит это по фронтам защёлки перелёта, плавно
 *  сводит задание к нулю, дожидается останова и запускает мотор заново
 *  штатным пуском. Включается только командой HV1 и только в SP1.
 * ========================================================================== */
static void sp1_hunt_step(uint32_t now_ms)
{
  uint8_t hunting = (sp1_hunt_state == SP1_HUNT_DETECT ||
                     sp1_hunt_state == SP1_HUNT_DECEL ||
                     sp1_hunt_state == SP1_HUNT_WAIT_STOP ||
                     sp1_hunt_state == SP1_HUNT_RESTART ||
                     sp1_hunt_state == SP1_HUNT_COOLDOWN);

  if (mc_trip != TRIP_NONE || mc_cal_busy() ||
      ol_mode || tq_mode || spd_src != 1u)
  {
    /* Авария или смена режима: начатый цикл доводим в LOCKOUT, чтобы
       рампа не вернулась к заданию и мотор не поехал сам. */
    sp1_hunt_state = hunting ? SP1_HUNT_LOCKOUT : SP1_HUNT_IDLE;
    sp1_hunt_stable_ms = now_ms;
    sp1_hunt_win_ms = now_ms;
    sp1_hunt_hold_ms = 0u;
    sp1_hunt_edges = 0u;
    sp1_hunt_peak_err = 0;
    sp1_hunt_latch_prev = rpm_over_latch;
    return;
  }

  if (!mc_inverter_on)
  {
    /* Ручной стоп отменяет цикл и снимает LOCKOUT; история лимита
       сохраняется, иначе OFF/ON обходил бы защиту от частых пусков. */
    sp1_hunt_state = SP1_HUNT_IDLE;
    sp1_hunt_stable_ms = now_ms;
    sp1_hunt_win_ms = now_ms;
    sp1_hunt_hold_ms = 0u;
    sp1_hunt_edges = 0u;
    sp1_hunt_peak_err = 0;
    sp1_hunt_latch_prev = rpm_over_latch;
    return;
  }

  /* HV0 не начинает новых циклов, но начатый доводит до останова. */
  if (!sp1_hunt_enable &&
      (sp1_hunt_state == SP1_HUNT_IDLE || sp1_hunt_state == SP1_HUNT_DETECT))
  {
    sp1_hunt_state = SP1_HUNT_IDLE;
    sp1_hunt_stable_ms = now_ms;
    sp1_hunt_hold_ms = 0u;
    sp1_hunt_edges = 0u;
    sp1_hunt_peak_err = 0;
    sp1_hunt_latch_prev = rpm_over_latch;
    return;
  }

  if (sp1_hunt_state == SP1_HUNT_LOCKOUT)
  {
    sp1_hunt_stable_ms = now_ms;
    return;
  }

  uint8_t latch = rpm_over_latch;
  int32_t req = sp1_hunt_req_rpm;
  int32_t dreq = req - rpm_ramp;
  if (dreq < 0) dreq = -dreq;

  switch (sp1_hunt_state)
  {
    case SP1_HUNT_IDLE:
      if (req >= (int32_t)HCFG(SP1_HCFG_MIN_RPM) && dreq <= 50 &&
          soft_start >= (uint32_t)PWM_MAX)
      {
        if (sp1_hunt_stable_ms == 0u) sp1_hunt_stable_ms = now_ms;
        if ((uint32_t)(now_ms - sp1_hunt_stable_ms) >= HCFG(SP1_HCFG_STABLE_MS))
        {
          sp1_hunt_state = SP1_HUNT_DETECT;
          sp1_hunt_win_ms = now_ms;
          sp1_hunt_edges = 0u;
          sp1_hunt_peak_err = 0;
          sp1_hunt_base_req = req;      /* опорное задание */
          sp1_hunt_peak_i = i_ff_slow;  /* ток до события */
          sp1_hunt_latch_prev = latch;
        }
      }
      else sp1_hunt_stable_ms = now_ms;
      break;

    case SP1_HUNT_DETECT:
    {
      int32_t e = mc_rpm_meas - mc_rpm_set;
      if (e < 0) e = -e;
      if (e > sp1_hunt_peak_err) sp1_hunt_peak_err = e;

      if (latch && !sp1_hunt_latch_prev && sp1_hunt_edges < UINT16_MAX)
        sp1_hunt_edges++;

      int32_t dref = req - sp1_hunt_base_req;
      if (dref < 0) dref = -dref;

      /* Пороги проверяем ДО сброса окна, иначе фронты на границе 6 с теряются. */
      if (dref > 50)
      {
        sp1_hunt_state = SP1_HUNT_IDLE;   /* задание сменили вручную */
        sp1_hunt_stable_ms = now_ms;
      }
      else if (sp1_hunt_edges >= HCFG(SP1_HCFG_EDGES) &&
               sp1_hunt_peak_err > (int32_t)HCFG(SP1_HCFG_PEAK_ERR_RPM))
      {
        sp1_hunt_resume_rpm = req;
        if (sp1_hunt_events < UINT16_MAX) sp1_hunt_events++;
        sp1_hunt_hold_ms = 0u;
        sp1_hunt_state = SP1_HUNT_DECEL;
      }
      else if ((uint32_t)(now_ms - sp1_hunt_win_ms) >= HCFG(SP1_HCFG_WINDOW_MS))
      {
        sp1_hunt_win_ms = now_ms;
        sp1_hunt_edges = 0u;
        sp1_hunt_peak_err = 0;
      }
      break;
    }

    case SP1_HUNT_DECEL:
      if (rpm_ramp <= 0)
      {
        sp1_hunt_stop_ms = now_ms;
        sp1_hunt_hold_ms = 0u;
        sp1_hunt_state = SP1_HUNT_WAIT_STOP;
      }
      break;

    case SP1_HUNT_WAIT_STOP:
    {
      int32_t a = mc_i_meas;
      if (a < 0) a = -a;
      int32_t am = mc_rpm_meas;
      if (am < 0) am = -am;
      uint8_t stopped = (am < (int32_t)HCFG(SP1_HCFG_STOP_MODEL_RPM)) &&
                        (mc_rpm_enc < (int32_t)HCFG(SP1_HCFG_STOP_ENC_RPM)) &&
                        (mc_rpm_enc > -(int32_t)HCFG(SP1_HCFG_STOP_ENC_RPM)) &&
                        (mc_duty < HCFG(SP1_HCFG_STOP_DUTY));
      (void)a;
      if (stopped)
      {
        if (sp1_hunt_hold_ms == 0u) sp1_hunt_hold_ms = now_ms;
        if ((uint32_t)(now_ms - sp1_hunt_hold_ms) >= HCFG(SP1_HCFG_STOP_HOLD_MS))
        {
          uint8_t recent = 0u;
          for (uint8_t k = 0u; k < sp1_hunt_t_count; k++)
            if ((uint32_t)(now_ms - sp1_hunt_t[k]) < HCFG(SP1_HCFG_RESTART_WINDOW_MS))
              recent++;

          if (recent >= HCFG(SP1_HCFG_RESTART_LIMIT) || !sp1_hunt_enable)
          {
            /* Лимит или HV0: доехали до останова и больше не запускаемся. */
            sp1_hunt_state = SP1_HUNT_LOCKOUT;
          }
          else
          {
            sp1_hunt_t[sp1_hunt_ti] = now_ms;
            sp1_hunt_ti = (uint8_t)((sp1_hunt_ti + 1u) % SP1_HUNT_RESTARTS_CAP);
            if (sp1_hunt_t_count < HCFG(SP1_HCFG_RESTART_LIMIT) &&
                sp1_hunt_t_count < SP1_HUNT_RESTARTS_CAP)
              sp1_hunt_t_count++;
            if (sp1_hunt_restarts < UINT16_MAX) sp1_hunt_restarts++;
            control_reset(1);            /* штатный пуск: soft_start, slew, PI */
            sp1_hunt_hold_ms = 0u;
            sp1_hunt_restart_ms = now_ms;
            sp1_hunt_ramp_ms = now_ms;
            sp1_hunt_attempt = 0u;
            sp1_hunt_phase = 0u;
            sp1_hunt_phase_ms = now_ms;
            sp1_hunt_kick_active = 0u;
            sp1_hunt_motion_ms = 0u;
            sp1_hunt_drop_ms = 0u;
            sp1_hunt_state = SP1_HUNT_RESTART;
          }
        }
      }
      else sp1_hunt_hold_ms = 0u;

      if (sp1_hunt_state == SP1_HUNT_WAIT_STOP &&
          (uint32_t)(now_ms - sp1_hunt_stop_ms) >= HCFG(SP1_HCFG_STOP_TIMEOUT_MS))
        sp1_hunt_state = SP1_HUNT_LOCKOUT;
      break;
    }

    case SP1_HUNT_RESTART:
    {
      uint32_t elapsed = (uint32_t)(now_ms - sp1_hunt_restart_ms);

      int32_t vm = mc_rpm_meas;
      if (vm < 0) vm = -vm;
      int32_t enc = mc_rpm_enc;
      if (enc < 0) enc = -enc;

      /* Движение подтверждаем выдержкой: одиночный выброс не в счёт. */
      if (vm >= SP1_HUNT_MOTION_RPM &&
          enc_ring_cnt >= 2u && enc >= SP1_HUNT_MOTION_RPM)
      {
        if (sp1_hunt_motion_ms == 0u) sp1_hunt_motion_ms = now_ms;
        if (sp1_hunt_phase != 3u &&
            (uint32_t)(now_ms - sp1_hunt_motion_ms) >= SP1_HUNT_CONFIRM_MS)
        {
          /* Схват засчитываем здесь: при раннем подтверждении ветка
             окончания KICK_MS уже не выполняется, и без этого счётчик
             попыток не рос — цикл «схват-падение» доходил только до
             таймаута. */
          if (sp1_hunt_phase == 1u && sp1_hunt_attempt < UINT8_MAX)
            sp1_hunt_attempt++;
          sp1_hunt_phase = 3u;
          sp1_hunt_kick_active = 0u;
          sp_kick_reset = 1u;
        }
      }
      else sp1_hunt_motion_ms = 0u;

      /* Мотор встал после схвата — снова подхват. Попытки НЕ обнуляем:
         иначе цикл «схват-падение» крутится до таймаута, а не до лимита. */
      if (sp1_hunt_phase == 3u &&
          vm < SP1_HUNT_DROP_RPM && enc < SP1_HUNT_DROP_ENC_RPM)
      {
        if (sp1_hunt_drop_ms == 0u) sp1_hunt_drop_ms = now_ms;
        if ((uint32_t)(now_ms - sp1_hunt_drop_ms) >= SP1_HUNT_DROP_CONFIRM_MS)
        {
          sp1_hunt_drop_ms = 0u;
          sp1_hunt_motion_ms = 0u;
          if (sp1_hunt_attempt >= HCFG(SP1_HCFG_ATTEMPTS))
            sp1_hunt_state = SP1_HUNT_LOCKOUT;
          else
          {
            sp1_hunt_phase = 1u;
            sp1_hunt_phase_ms = now_ms;
            sp1_hunt_kick_active = 1u;
            sp_kick_reset = 1u;
          }
        }
      }
      else sp1_hunt_drop_ms = 0u;

      /* Профиль попыток: пауза — подхват — пауза … до attempts. */
      if (elapsed < HCFG(SP1_HCFG_FIRST_DELAY_MS))
        sp1_hunt_kick_active = 0u;
      else if (sp1_hunt_phase == 0u)
      {
        sp1_hunt_phase = 1u;
        sp1_hunt_phase_ms = now_ms;
        sp1_hunt_kick_active = 1u;
        sp_kick_reset = 1u;
      }
      else if (sp1_hunt_phase == 1u)
      {
        if ((uint32_t)(now_ms - sp1_hunt_phase_ms) >= HCFG(SP1_HCFG_KICK_MS))
        {
          sp1_hunt_kick_active = 0u;
          sp_kick_reset = 1u;
          if (sp1_hunt_attempt < UINT8_MAX) sp1_hunt_attempt++;
          if (sp1_hunt_attempt >= HCFG(SP1_HCFG_ATTEMPTS))
            sp1_hunt_state = SP1_HUNT_LOCKOUT;
          else
          {
            sp1_hunt_phase = 2u;
            sp1_hunt_phase_ms = now_ms;
          }
        }
      }
      else if (sp1_hunt_phase == 2u)
      {
        if ((uint32_t)(now_ms - sp1_hunt_phase_ms) >= HCFG(SP1_HCFG_RETRY_PAUSE_MS))
        {
          sp1_hunt_phase = 1u;
          sp1_hunt_phase_ms = now_ms;
          sp1_hunt_kick_active = 1u;
          sp_kick_reset = 1u;
        }
      }

      int32_t e = mc_rpm_meas - mc_rpm_set;
      if (e < 0) e = -e;
      if (soft_start >= (uint32_t)PWM_MAX && dreq <= 50 && e < 100)
      {
        if (sp1_hunt_hold_ms == 0u) sp1_hunt_hold_ms = now_ms;
        if ((uint32_t)(now_ms - sp1_hunt_hold_ms) >= HCFG(SP1_HCFG_POST_START_MS))
        {
          sp1_hunt_hold_ms = 0u;
          sp1_hunt_stable_ms = now_ms;
          sp1_hunt_kick_active = 0u;
          sp1_hunt_state = SP1_HUNT_COOLDOWN;
        }
      }
      else sp1_hunt_hold_ms = 0u;

      /* Пока рампа ещё ползёт к заданию, таймаут не считаем: иначе медленный
         разгон до 3000 съедает все 20 с, и мотор блокируется на полпути.
         Отдельная метка, чтобы это не задерживало паузу перед подхватом. */
      if (dreq > 50) sp1_hunt_ramp_ms = now_ms;
      if (sp1_hunt_state == SP1_HUNT_RESTART &&
          (uint32_t)(now_ms - sp1_hunt_ramp_ms) >= HCFG(SP1_HCFG_RESTART_TIMEOUT_MS))
        sp1_hunt_state = SP1_HUNT_LOCKOUT;
      break;
    }

    case SP1_HUNT_COOLDOWN:
      if ((uint32_t)(now_ms - sp1_hunt_stable_ms) >= SP1_HUNT_COOLDOWN_MS)
      {
        sp1_hunt_stable_ms = now_ms;
        sp1_hunt_state = SP1_HUNT_IDLE;
      }
      break;

    default:
      sp1_hunt_state = SP1_HUNT_IDLE;
      break;
  }

  sp1_hunt_latch_prev = latch;
}

void mc_hunt_reset(void)
{
  sp1_hunt_state = SP1_HUNT_IDLE;
  sp1_hunt_stable_ms = HAL_GetTick();
  sp1_hunt_hold_ms = 0u;
  sp1_hunt_attempt = 0u;
  sp1_hunt_phase = 0u;
  sp1_hunt_phase_ms = 0u;
  sp1_hunt_kick_active = 0u;
  sp1_hunt_motion_ms = 0u;
  sp1_hunt_drop_ms = 0u;
  sp1_hunt_ramp_ms = 0u;
}

void mc_task(void)
{
  /* Автомат мог остаться в LOCKOUT после останова: снимаем его при
     выключенном инверторе, не дожидаясь такта контура. */
  if (!mc_inverter_on && sp1_hunt_state == SP1_HUNT_LOCKOUT)
    sp1_hunt_state = SP1_HUNT_IDLE;

  uint8_t processed = 0;
  uint8_t slow_tick = 0;   /* 1 — этот блок совпал с тактом контура скорости */
  static uint8_t off_reset_done = 0u;

  /* БЫЛО: один блок за вызов — всё, что пришло за время отрисовки
     экрана, терялось (ovr рос). СТАЛО: разбираем все готовые блоки
     подряд в цикле, пока буфер снова не освободится. */
  while (half_ready || full_ready)
  {
    uint16_t seq = adc_seq;
    /* Если с прошлой обработки DMA выдал больше одного полубуфера, буфер
       уже перезаписан: pending-половина невалидна. Отбрасываем и
       ресинхронизируемся, чтобы не читать половину, в которую пишет DMA. */
    if ((uint16_t)(seq - adc_seq_seen) > 1u)
    {
      adc_seq_seen = seq;
      half_ready = 0;
      full_ready = 0;
      adc_overrun++;
      duty_tract_sat = 0u;
      break;
    }
    adc_seq_seen = seq;

    if (!mc_inverter_on) calx_stop_seen = 1u;   /* выход пропадал между шагами */
    const volatile uint16_t *blk;
    if (half_ready)      { half_ready = 0; blk = &mc_adc_buf[0]; }
    else                 { full_ready = 0; blk = &mc_adc_buf[ADC_BUF_LEN / 2]; }

    loop_alive_us = mc_us();
    processed = 1;

    uint32_t now_us = mc_us();
    uint32_t dt_us = BLOCK_DT_US;

    process_block(blk);
    button_task();

  /* --- статистика датчиков: скользящее окно 1 с --- */
  {
    int32_t delta = (int32_t)mc_pot_raw - (int32_t)pot_prev;
    int32_t dir = (delta > 30) ? 1 : ((delta < -30) ? -1 : 0);
    if (dir != 0 && pot_dir != 0 && dir != pot_dir) pot_glitch_win++;
    if (dir != 0) pot_dir = dir;
    pot_prev = mc_pot_raw;

    if ((now_us - enc_stat_us) > 1000000u)
    {
      enc_stat_us = now_us;
      enc_glitch_win = enc_glitch; enc_good_win = enc_good;
      enc_glitch = 0; enc_good = 0;
      pot_glitch_win = 0;
    }
  }

  /* --- контур скорости: каждый speed_loop_div-й тик (~225 Гц) ---
     slow_tick помечает именно этот тик: внешний ПИД, прямая связь по току
     и обновление измерений живут только здесь. Между обновлениями их выход
     удерживается, а на быстром такте остаётся только ограничитель скорости
     нарастания уставки тока. */
  if ((++tick_cnt % (speed_loop_div ? speed_loop_div : 4u)) == 0u)
  {
    speed_and_limits(dt_us * (speed_loop_div ? speed_loop_div : 4u));
    slow_tick = 1u;
  }

  /* ======================= ВЫРАБОТКА ШИМ ============================== */
  if (mc_inverter_on) off_reset_done = 0u;
  if (!mc_inverter_on)
  {
    if (!off_reset_done)
    {
      control_reset(3);
      off_reset_done = 1u;
    }
    pot_zero_tick = 0;
  }
  else if (mc_trip != TRIP_NONE)
  {
    mc_duty = 0;
    pwm_apply(0);
    ci_integral_fx = 0;
    sp_integral_fx = 0;
    /* Уставку внешнего контура тоже в ноль: иначе RS или авторестарт по OC
       вернулись бы со старой уставкой, и slew потащил бы ток к ней сразу
       после снятия защиты. */
    sp_want = 0;
    i_ref_slew = 0;
    mc_i_ref = 0;
    sp_want_pid = 0;
    sp_ff = 0;
    i_ff_slow = 0;      /* среднее тока — тоже, иначе после снятия защиты
                           добавка утащит уставку вниз от прежнего тока */
    duty_tract_sat = 0u;
    /* Тяговая рампа — в ноль. Иначе авторестарт TRIP_OC в тяге возвращался бы
       со старым моментом (mc_i_ref = tq_ref_ramp на первом же блоке), тогда как
       RS через mc_trip_reset() обнуляет его. Поведение двух путей должно
       совпадать: после любой защёлки момент набирается заново с нуля. */
    tq_ref_ramp = 0;

    /* Авторестарт ТОЛЬКО для перегрузки по току в режиме 0. Пик, I^2t,
       обрыв энкодера и разгон — защёлки, снимаются командой RS или
       перезапуском кнопкой. */
    if (mc_trip == TRIP_OC && current_prot_mode == 0 &&
        !calx_trip_seen &&   /* авария во время калибровки — только вручную */
        (HAL_GetTick() - trip_time_ms) >= pause_time_ms)
    {
      mc_trip = TRIP_NONE;
      oc_frames = 0;
      soft_start = 0;
    }
  }
  else
  {
    /* ===== РАЗОМКНУТЫЙ КОНТУР =====================================
       Оба ПИД-контура пропускаем целиком: ШИМ идёт на ключ как есть.
       Интегралы держим в нуле, иначе при возврате в обычный режим они
       выстрелят накопленной за время отладки суммой. */
    if (ol_mode)
    {
      uint32_t d = ol_duty;

      if (ol_pot)   /* потенциометр -> ШИМ напрямую, 0..PWM_MAX */
        d = (mc_pot_raw * (uint32_t)PWM_MAX) / 4095u;

      if (d > (uint32_t)PWM_MAX) d = (uint32_t)PWM_MAX;

      /* Плавное нарастание оставляем: скачок ШИМ с нуля на полную —
         это бросок тока через ключ. */
      if (soft_start < (uint32_t)PWM_MAX && d > soft_start) d = soft_start;

      mc_duty = d;
      pwm_apply(mc_duty);

      ci_integral_fx = 0;
      sp_integral_fx = 0;
      mc_i_ref = 0;
      /* Пока режим разомкнут, уставка контура не должна хранить прежнее
         значение: при выходе из OL первый же такт потянул бы ток к ней. */
      sp_want = 0;
      i_ref_slew = 0;
      sp_want_pid = 0;
      sp_ff = 0;
      i_ff_slow = 0;
      duty_tract_sat = 0u;
      continue;          /* не return: мы внутри цикла по блокам АЦП */
    }

    /* Потенциометр оборотов в нуле — стоп или стоп по ручке тока в тяге.
       В обычном режиме при активном виртуальном задатчике (ползунок RV)
       физический PA2 может стоять в нуле — это НЕ команда стоп. Раньше
       проверка игнорировала rpm_virt_sw и через 150 мс гасила ШИМ, хотя
       задание было с ползунка; в SP1/SP2 это выглядело как «пуск не
       работает». В тяге по-прежнему смотрим PA3. */
    uint32_t pot_stop = tq_mode ? tq_pot_raw : mc_pot_raw;
    uint8_t pot_is_stop = (tq_mode || !rpm_virt_sw) ? 1u : 0u;
    if (pot_is_stop && pot_stop < 50u)
    {
      if (pot_zero_tick == 0) pot_zero_tick = HAL_GetTick();
      if ((HAL_GetTick() - pot_zero_tick) > 150u)
      {
        mc_duty = 0; pwm_apply(0);
        sp_integral_fx = 0; ci_integral_fx = 0;
        sp_kick_reset = 1u;   /* повторный пуск должен снова получить подхват */
        duty_tract_sat = 0u;
        continue;      /* не return: мы внутри цикла по блокам АЦП */
      }
    }
    else pot_zero_tick = 0;

    /* --- 1. внешний контур: сколько тока просим --- */
    int32_t i_max = (int32_t)current_limit;

    /* Режим 2 (тест): защиты отключены, но ток всё равно физически
       ограничен внутренним контуром — по построению, а не таймером */
    if (current_prot_mode == 2) i_max = (int32_t)(current_limit_set * 2u);

    /* --- Быстрый клип уставки по пределу тока ---------------------------
       speed_loop() и прямая связь считаются раз в 4.44 мс, а i_max может
       уменьшиться между их вызовами (ручка PA3, команда CL, смена режима).
       Без клипа здесь уставка жила бы выше предела до следующего такта
       контура. Ограничиваем и удерживаемую sp_want, и текущий выход slew:
       вверх это ничего не поднимает, только не даёт превысить предел. */
    int32_t i_clip = i_max;
    if (sp1_hunt_state == SP1_HUNT_RESTART && sp1_hunt_phase != 3u)
    {
      /* Профильные потолки — только до подтверждения движения. В фазе 3
         мотор уже крутится, и «120 % тока до события» могло оказаться ниже
         тока удержания: вал вставал, шёл новый подхват, и так до таймаута
         (лог 15-30-34). После схвата работает штатный предел тока. */
      if (sp1_hunt_kick_active)
      {
        int32_t kc = (int32_t)((uint64_t)current_limit_set *
                               HCFG(SP1_HCFG_KICK_PCT) / 100u);
        if (i_clip > kc) i_clip = kc;
      }
      else if (sp1_hunt_peak_i > 0)
      {
        int32_t rc = (int32_t)((uint64_t)sp1_hunt_peak_i *
                               HCFG(SP1_HCFG_RESTART_I_PCT) / 100u);
        if (i_clip > rc) i_clip = rc;
      }
    }
    if (sp_want > i_clip) sp_want = i_clip;
    if (sp_want_pid > i_clip) sp_want_pid = i_clip;
    if (i_ref_slew > i_clip) i_ref_slew = i_clip;

    /* --- Переход ТЯГА -> КОНТУР СКОРОСТИ ---------------------------------
       В тяге i_ff_slow не обновляется, а i_ref_slew не следует за
       tq_ref_ramp. Если выйти из тяги молча, среднее тока окажется
       устаревшим (первая добавка даст ложный импульс до ±20 % предела),
       а slew потащит уставку к давно прошедшему значению. Один раз на
       переходе берём фактический ток и текущую тяговую уставку. */
    {
      static uint8_t tq_prev = 0u;
      if (tq_prev && !tq_mode)
      {
        i_ff_slow   = mc_i_meas;
        sp_ff       = 0;
        i_ref_slew  = tq_ref_ramp;
        sp_want     = tq_ref_ramp;
        sp_want_pid = tq_ref_ramp;
      }
      tq_prev = tq_mode;
    }

    if (tq_mode)
    {
      /* ---- ТЯГА: ток = ручка PA3, обороты свободны ----------------- */
      int32_t want = (int32_t)tq_pot_raw;

      /* свой предел момента: в тяге его обычно хотят выше */
      int32_t tq_lim = (int32_t)(tq_imax ? tq_imax : current_limit_set);
      if (want > tq_lim) want = tq_lim;

      /* мёртвая зона: шум потенциометра в нуле иначе дёргает вал */
      if (want < (int32_t)tq_dz) want = 0;
      else if (tq_floor && want < (int32_t)tq_floor)
        want = (int32_t)tq_floor;   /* ток трогания: сразу от порога */

      /* плавный сброс у потолка оборотов. Обрыв на потолке даёт рывок
         и раскачку, поэтому душим током за tq_band до него. */
      int32_t soft = (int32_t)tq_rpm_cap - (int32_t)tq_band;
      if (soft < 0) soft = 0;
      if (mc_rpm_meas > soft && tq_band > 0)
      {
        int32_t over = mc_rpm_meas - soft;
        int32_t k = 256 - (over * 256) / (int32_t)tq_band;
        if (k < 0) k = 0;
        want = (want * k) >> 8;
      }

      /* рампа тока — ограничение рывка. Строго раз в 40 мс, как RU/RD. */
      if ((mc_us() - tq_ramp_us) >= RAMP_PERIOD_US)
      {
        tq_ramp_us = mc_us();
        int32_t step = (int32_t)(tq_rate ? tq_rate : 15u);
        if (tq_ref_ramp < want)
          tq_ref_ramp = (want - tq_ref_ramp > step) ? tq_ref_ramp + step : want;
        else if (tq_ref_ramp > want)
          tq_ref_ramp = (tq_ref_ramp - want > step) ? tq_ref_ramp - step : want;
      }
      mc_i_ref = tq_ref_ramp;
      sp_want = tq_ref_ramp;   /* возврат в контур скорости — без ступеньки */

      /* стоянка под током: мотор без обдува с полным током греется
         быстрее, чем это увидит I^2t. Отдельный честный счётчик. */
      if (tq_hold_ms && mc_rpm_meas < 30 && mc_i_meas > (int32_t)(tq_lim / 3))
      {
        if (tq_hold_us == 0) tq_hold_us = HAL_GetTick();
        else if ((HAL_GetTick() - tq_hold_us) > tq_hold_ms)
          trip_set(TRIP_TQ_HOLD);
      }
      else tq_hold_us = 0;

      sp_integral_fx = 0;   /* контур скорости спит — интеграл не копим */
    }
    else
    {
      /* --- Внешний контур считается РАЗ В ТАКТ КОНТУРА (~225 Гц) --------
         Раньше speed_loop() вызывался на каждом блоке АЦП (~3.6 кГц), то
         есть 16 раз по одному и тому же измерению, и каждый раз копил
         err * 4.44 мс. Интеграл шёл в 16 раз быстрее реального времени,
         P и D пересчитывались по устаревшим данным. Теперь ПИД и прямая
         связь работают только на slow_tick, а между обновлениями их
         решение удерживается в sp_want: медленная петля одна, на быстром
         такте остались только slew и контур тока. */
      if (slow_tick)
      {
        /* ВНИМАНИЕ: здесь dt_us — БЫСТРЫЙ шаг (BLOCK_DT_US = 277 мкс), потому
           что это mc_task, а не speed_and_limits. Умножение на div даёт
           реальный интервал между вызовами контура (4432 мкс при SL=16).
           Второй раз не масштабировать: внутри speed_loop() шаг идёт в
           интегратор как есть, isc при SP_INT_EQ_DIV=0 равен 1. */
        int32_t i_max_hunt = i_max;
        if (sp1_hunt_state == SP1_HUNT_RESTART && sp1_hunt_phase != 3u &&
            sp1_hunt_peak_i > 0)
        {
          int32_t lim = sp1_hunt_peak_i + sp1_hunt_peak_i * 3 / 10;
          if (i_max_hunt > lim) i_max_hunt = lim;
        }
        sp_want_pid = speed_loop(mc_rpm_set, mc_rpm_meas, i_max_hunt,
                                 dt_us * (speed_loop_div ? speed_loop_div : 4u));
        sp_want = sp_want_pid;
        sp_ff   = 0;    /* добавки нет, если прямая связь не работает */

        /* --- Прямая связь по току --------------------------------------
           Наброс нагрузки виден по току раньше, чем по оборотам. Берём
           отклонение от медленного среднего, чтобы не давать постоянного
           смещения: в установившемся режиме добавка равна нулю.
           Коэффициент 1/3 подобран по записям: при 1/2 добавка перекрывала
           работу ПИД и контур «подгазовывал». Добавка ограничена ±20 %
           предела тока: больший выброс тока виден и без выхода за эту вилку,
           а одному броску тока выкрутить уставку на весь предел не даём.
           Итоговая уставка в любом случае не выше current_limit.
           Фильтр среднего обновляется здесь же: 256 вызовов по 4.44 мс —
           это ~1.14 с; отклонение живёт дольше и FF успевает на наброс. */
        i_ff_slow += (mc_i_meas - i_ff_slow) / 256;

        /* Отклонение сглаживаем ОТДЕЛЬНО от среднего: сырое отклонение на ШИМ
           шумит и дёргало бы уставку. Затем мёртвая зона и коэффициент 1/3. */
        {
          int32_t d = mc_i_meas - i_ff_slow;
          ff_dev += (d - ff_dev) >> I_FF_DEV_SHIFT;
        }
        if (spd_act && !mc_model_ff_off)
        {
          int32_t dfi = ff_dev;
          int32_t dlim = (int32_t)(current_limit / 5u);   /* ±20 % предела */

          if (dfi < I_FF_THR_CNT && dfi > -I_FF_THR_CNT) dfi = 0;  /* мелочь не двигает уставку */
          else dfi /= 3;
#if I_FF_POS_ONLY
          if (dfi < 0) dfi = 0;   /* только наброс нагрузки, на сбросе работает ПИД */
#endif
          if (dfi >  dlim) dfi =  dlim;
          if (dfi < -dlim) dfi = -dlim;
          sp_ff = dfi;      /* для телеметрии: вклад прямой связи отдельно от ПИД */
          sp_want += dfi;
          if (sp_want > (int32_t)current_limit) sp_want = (int32_t)current_limit;
          if (sp_want < 0) sp_want = 0;
        }
      }

#if MC_SL_START_ENABLE
      /* На пуске моментом управляет автомат, а не ПИД: уставка тока
         задаётся ступенями mc_sl_i_cmd, slew и контур тока работают штатно.
         Интеграл держим в нуле — он начнёт копиться только после передачи. */
      if (mc_sl_start_active())
      {
        sp_want     = mc_sl_i_cmd;
        sp_want_pid = mc_sl_i_cmd;
        sp_ff       = 0;
        sp_integral_fx = 0;
      }
#endif

#if !MC_SL_START_ENABLE
      /* --- Стартовый подхват чистой модели (SP1) ----------------------
         На стоянке модель слепа (west=0), ПИД медленно набирает ток; пока
         оценка ненаблюдаема, держим ток трогания. Выше SP1_KICK_RPM —
         отпускаем, дальше штатный ПИД. Энкодер не участвует. */
      /* Подхват не должен работать, пока автомат намеренно гасит
         обороты: иначе он «тыркает» током и не даёт валу встать. */
      if (spd_src == 1u &&
          sp1_hunt_state != SP1_HUNT_DECEL &&
          sp1_hunt_state != SP1_HUNT_WAIT_STOP &&
          sp1_hunt_state != SP1_HUNT_LOCKOUT)
      {
        static uint32_t kick_us   = 0u;
        static uint8_t  kick_hold = 0u;
        if (!mc_inverter_on || sp_kick_reset)
        {
          kick_us = 0u;
          kick_hold = 0u;
          sp_kick_reset = 0u;
        }
        else
        {
          int32_t kick_i = (i_max * (int32_t)HCFG(SP1_HCFG_KICK_PCT)) / 100;
          uint8_t restart_phase = (sp1_hunt_state == SP1_HUNT_RESTART) ? 1u : 0u;
          if (!restart_phase && sp1_retry_state != SP1_RETRY_ACTIVE &&
              mc_rpm_meas >= SP1_KICK_RPM)
          {
            kick_us = 0u;
            kick_hold = 0u;
          }
          else
          {
            if (kick_us == 0u) kick_us = mc_us();
            if (restart_phase)
              kick_hold = sp1_hunt_kick_active;
            else
              kick_hold = ((mc_us() - kick_us) <= (SP1_KICK_MS * 1000u)) ? 1u : 0u;
            if (sp1_retry_state == SP1_RETRY_ACTIVE || kick_hold)
            {
              if (sp1_retry_state == SP1_RETRY_ACTIVE)
              {
                /* Одна попытка: ровно ограниченный ток, без права
                   обычному порогу 250 об/мин отменить запрос. */
                sp_want     = kick_i;
                sp_want_pid = kick_i;
              }
              else if (sp_want < kick_i)
              {
                sp_want     = kick_i;
                sp_want_pid = kick_i;
              }
              /* Пока держим ток трогания, интегратор не наматываем:
                 иначе после отпускания получим «бугор». */
              sp_integral_fx = 0;
            }
          }
        }
      }
#endif

      /* SP1 retry: ровно ограниченный ток, независимо от выхода ПИД. */
      if (sp1_retry_state == SP1_RETRY_ACTIVE)
      {
        int32_t retry_i = (i_max * (int32_t)SP1_RETRY_I_NUM) /
                          (int32_t)SP1_RETRY_I_DEN;
        sp_want        = retry_i;
        sp_want_pid    = retry_i;
        sp_integral_fx = 0;
      }

      /* Автомат гасит обороты: уставка тока строго ноль — без FF,
         подхвата и floor, иначе вал «тыркает» и не встаёт. */
      if (sp1_hunt_state == SP1_HUNT_DECEL ||
          sp1_hunt_state == SP1_HUNT_WAIT_STOP ||
          sp1_hunt_state == SP1_HUNT_LOCKOUT)
      {
        sp_want        = 0;
        sp_want_pid    = 0;
        sp_ff          = 0;
        sp_integral_fx = 0;
      }

      int32_t dslew = sp_want - i_ref_slew;
      /* В бездатчиковом режиме уставку ведём втрое медленнее: быстрые
         ступеньки тока и давали те самые «подгазовки» (по записи скачки
         до 0,56 А за кадр при p99). */
      int32_t slew_max = (int32_t)I_REF_SLEW_MAX;
      if (spd_act) slew_max /= 3;
      if (dslew >  slew_max) dslew =  slew_max;
      if (dslew < -slew_max) dslew = -slew_max;
      i_ref_slew += dslew;
      mc_i_ref = i_ref_slew;
      /* Бездатчиковый контур: шумная оценка иногда загоняет регулятор в ноль,
         мотор на мгновение отпускает и потом получает рывок — в записи это
         выглядели как периодические кадры duty=0 посреди ровной работы.
         Не даём уставке закрыться полностью, пока вал вращается: небольшой
         ток удержания (10 % предела) рвёт предельный цикл «вкл-выкл». */
      /* Удержание нужно только при недоборе оборотов: на перелёте (сброс
         нагрузки) оно подпитывает вал и разгоняет его до тысяч об/мин.
         Гистерезис MC_HOLD_HYST убирает дребезг floor у самой уставки. */
      if (spd_act && mc_inverter_on && mc_rpm_meas > 200 &&
          mc_rpm_meas < mc_rpm_set - MC_HOLD_HYST &&
          sp1_hunt_state != SP1_HUNT_DETECT &&
          sp1_hunt_state != SP1_HUNT_DECEL &&
          sp1_hunt_state != SP1_HUNT_WAIT_STOP &&
          sp1_hunt_state != SP1_HUNT_RESTART &&
          sp1_hunt_state != SP1_HUNT_COOLDOWN &&
          sp1_hunt_state != SP1_HUNT_LOCKOUT)
      {
        int32_t fl = i_max / 10;      /* от действующего предела (режим 2) */
        if (mc_i_ref < fl) mc_i_ref = fl;
      }

      /* Перелёт: сброс нагрузки раскрутил вал выше задания. Не обнуляем
         уставку мгновенно — от этого обрывается момент и мотор проваливается
         до нуля. Тянем её вниз ускоренным шагом slew: напряжение снимается
         быстро, но плавно. Гистерезис входа/выхода убирает пилу
         «сбросил-разогнал». */
      if (!mc_inverter_on) rpm_over_latch = 0u;
      else if (spd_act)
      {
        /* Вход — по прогнозу (оценка + производная·Tlead), выход — по
           фактической оценке, когда она уже не растёт. */
        int32_t trip_rpm = mc_rpm_meas;
        if (spd_src == 1u && mc_rpm_set >= SP1_APPROACH_MIN_RPM &&
            sp1_dmeas_rpm_s > 0)
          trip_rpm += (int32_t)(((int64_t)sp1_dmeas_rpm_s *
                                (int64_t)SP1_OVER_LEAD_US) / 1000000LL);

        if (spd_src == 1u && mc_rpm_set < MC_SP1_MIN_RPM)
          rpm_over_latch = 0u;
        else if (!rpm_over_latch)
        {
          if (trip_rpm > mc_rpm_set + RPM_OVER_OK)
          {
            rpm_over_latch = 1u;
            lat_set   = mc_rpm_set;
            lat_meas  = mc_rpm_meas;
            lat_dmeas = sp1_dmeas_rpm_s;
            lat_trip  = trip_rpm;
            if (lat_count < 0xFFFFu) lat_count++;
            lat_hold  = 12u;   /* 6 кадров lt через тик, ~1.1 с */
          }
        }
        else if (spd_src == 1u)
        {
          int32_t release = (mc_rpm_set >= SP1_APPROACH_MIN_RPM)
                          ? SP1_OVER_RELEASE_HIGH : RPM_OVER_RELEASE;
          if (mc_rpm_meas < mc_rpm_set - release &&
              (mc_rpm_set < SP1_APPROACH_MIN_RPM || sp1_dmeas_rpm_s <= 0))
            rpm_over_latch = 0u;
        }
        else if (mc_rpm_meas < mc_rpm_set + RPM_OVER_HYST)
          rpm_over_latch = 0u;
      }
      if (spd_act && mc_inverter_on && rpm_over_latch)
      {
        i_ref_slew -= (int32_t)I_REF_SLEW_MAX * 2;
        if (i_ref_slew < 0) i_ref_slew = 0;
        mc_i_ref = i_ref_slew;
      }

      if (sp1_hunt_state == SP1_HUNT_RESTART && sp1_hunt_phase != 3u)
      {
        int32_t cap = 0;
        if (sp1_hunt_kick_active)
          cap = (int32_t)((uint64_t)current_limit_set *
                          HCFG(SP1_HCFG_KICK_PCT) / 100u);
        else if (sp1_hunt_peak_i > 0)
          cap = (int32_t)((uint64_t)sp1_hunt_peak_i *
                          HCFG(SP1_HCFG_RESTART_I_PCT) / 100u);
        if (cap > 0)
        {
          if (sp_want > cap) sp_want = cap;
          if (sp_want_pid > cap) sp_want_pid = cap;
          if (mc_i_ref > cap) mc_i_ref = cap;
          if (i_ref_slew > cap) i_ref_slew = cap;
        }
      }

      sp1_hunt_step(HAL_GetTick());

      tq_ref_ramp = mc_i_meas;   /* бесшовный переход в тягу */
      tq_hold_us = 0;
    }

#if MC_SL_START_ENABLE
    /* PRECHARGE: мост закрыт, ток ноль, ждём начала разгона.
       FAULT: пуск не удался — тоже держим выход в нуле, пока не будет нового
       старта через control_reset(1). Иначе после RS обычный ПИД незаметно
       подхватил бы привод другим алгоритмом управления. */
    if (mc_sl_state == MC_SL_PRECHARGE || mc_sl_state == MC_SL_FAULT)
    {
      mc_i_ref = 0;
      mc_duty = 0;
      ci_integral_fx = 0;
      pwm_apply(0);
      duty_tract_sat = 0u;
      continue;
    }
#endif

    /* --- 2. потолок ШИМ: soft-start + окно пуска --- */
    int32_t duty_max = PWM_MAX;
    if (soft_start < (uint32_t)PWM_MAX) duty_max = (int32_t)soft_start;

    /* Окно пуска ограничивает ШИМ только на раскрутке: 30 % от PWM_MAX —
       это ровно 27 % скважности, и если условие по времени не снимается
       (start_tick взводится повторно при сбросах контура), мотор навсегда
       остаётся без запаса по напряжению — на 6000 об/мин под нагрузкой он
       валился до 2500. Поэтому добавляем условие по оборотам: пока вал
       вращается, потолок пуска не действует. */
    if (START_PWM_MAX_PCT > 0 && mc_rpm_meas < 500 &&
        (HAL_GetTick() - start_tick) < START_PWM_TIME_MS)
    {
      int32_t sm = (PWM_MAX * (int32_t)START_PWM_MAX_PCT) / 100;
      if (duty_max > sm) duty_max = sm;
    }

    /* --- 2а. жёсткий предел скважности: защита от разноса ---
       Если энкодер откажет и обороты «пропадут», контур скорости начнёт
       просить всё больше тока, а тот — всё больше ШИМ. Этот потолок не даёт
       мотору разогнаться выше скорости, соответствующей заданному проценту.
       Задаётся командой DL, 0 = ограничение снято. */
    int32_t dl_pct = (int32_t)duty_lim_pct;
    /* SP1: жёсткий бэкстоп от разноса при потере наблюдаемости модели.
       Если DL не задан или задан выше — в SP1 действует 15 %, но пока
       датчик напряжения в доверии (независимый потолок по U ниже),
       разрешаем 25 %: иначе под нагрузкой мотор упирается в 13.5 %
       и проседает с 2500 до 1700. */
    if (spd_src == 1u)
    {
      int32_t cap = (u_valid && u_hi_dv > 0)
        ? (int32_t)SP1_DUTY_LIM_SENS : (int32_t)SP1_DUTY_LIM_PCT;
      if (dl_pct == 0 || dl_pct > cap) dl_pct = cap;
    }
    if (dl_pct > 0)
    {
      int32_t dl = ((int32_t)PWM_MAX * dl_pct) / 100;
      if (duty_max > dl) duty_max = dl;
    }

    /* --- 2б. потолок по измеренному напряжению: защита от разноса -------
       Независимый от модели канал. Ослепла модель — контур просит ток,
       скважность растёт, напряжение на клеммах лезет вверх; здесь оно
       упирается в UH, и скважность срезается по 3 промилле за такт.
       Работает только при живом и доверенном датчике: мёртвый датчик
       оставляет защиту целиком потолку по скважности (DL/SP1). */
    if (u_valid && u_hi_dv > 0 && mc_u_dv >= u_hi_dv)
    {
      int32_t cut = (int32_t)mc_duty - 3;
      if (cut < 0) cut = 0;
      if (duty_max > cut) duty_max = cut;
    }

    /* --- 3. внутренний контур: ШИМ под заданный ток --- */
    mc_duty = current_loop(mc_i_ref, mc_i_meas, duty_max, dt_us);
    /* Насыщение тракта: ШИМ в потолке, а ток не догоняет уставку. */
    duty_tract_sat = (mc_duty >= (duty_max - DUTY_SAT_MARGIN_CNT) &&
                      (mc_i_ref - mc_i_meas) > DUTY_SAT_I_LAG_CNT) ? 1u : 0u;
    pwm_apply(mc_duty);
  }
  }  /* конец while (half_ready || full_ready) */

  /* Сторож контура: ни одного блока не пришло (сбой АЦП/DMA) */
  if (!processed)
  {
    if (loop_alive_us && (mc_us() - loop_alive_us) > 100000u)
    {
      mc_duty = 0; pwm_apply(0);
      duty_tract_sat = 0u;
    }
  }

  /* --- телеметрия строго раз в 100 мс, один раз за вызов --- */
  if ((mc_us() - telem_last_us) >= TELEM_PERIOD_US)
  {
    telem_last_us = mc_us();
    telemetry();
  }

  /* --- трасса контура: из ГЛАВНОГО цикла, по строке за вызов, только USB.
     В telemetry() её не ставим: оттуда кадр уходит и в Wi-Fi мост, а строки
     T в нём ломают разбор на панели ESP. --- */
  trace_dump_step();
}

/* ==========================================================================
 *  ИНИЦИАЛИЗАЦИЯ
 * ========================================================================== */
/* --- Контроль стека -------------------------------------------------------
   Стек растёт вниз от _estack (вершина RAM из linker script). Заполняем
   сигнатурой свободную часть — от нижней границы зарезервированной области
   до текущего SP — и потом считаем, сколько байт сигнатуры уцелело. Разница
   даёт фактический максимум использования: запас видно без отладчика.
   Заливка делается в mc_init(), то есть рано: тяжёлый путь (телеметрия со
   snprintf, USB, обработчики) идёт позже, его сигнатура и зацепит.
   MC_STACK_BYTES должно совпадать с _Min_Stack_Size в linker script (0x400).
   Область heap не трогаем: она лежит НИЖЕ стека и в заливку не попадает. */
extern uint32_t _estack;          /* из STM32F103C8TX_FLASH.ld, вершина RAM */

#define MC_STACK_BYTES   1024u    /* = _Min_Stack_Size в linker script */
#define MC_STACK_SIGN    0xA5A5A5A5u
#define MC_STACK_GUARD   32u      /* не заливать под самым SP */

static uint32_t stk_lo = 0u;      /* нижняя граница области стека */
static uint8_t  stk_ok = 0u;

static void stack_mark(void)
{
  uint32_t sp  = (uint32_t)__get_MSP();
  uint32_t lo  = (uint32_t)&_estack - MC_STACK_BYTES;
  uint32_t end = (sp > MC_STACK_GUARD) ? (sp - MC_STACK_GUARD) : sp;

  stk_lo = lo;
  stk_ok = 0u;
  if (end <= lo) return;          /* некуда заливать — молча выходим */

  for (uint32_t *p = (uint32_t *)lo; p < (uint32_t *)end; p++) *p = MC_STACK_SIGN;
  stk_ok = 1u;
}

/* Сколько байт стека реально использовано на момент вызова. */
uint32_t mc_stack_used(void)
{
  if (!stk_ok) return 0u;

  const uint32_t *p = (const uint32_t *)stk_lo;
  const uint32_t *e = (const uint32_t *)&_estack;
  while (p < e && *p == MC_STACK_SIGN) p++;
  return (uint32_t)((uint32_t)&_estack - (uint32_t)p);
}

/* --- Команды USB: ISR только копирует строку -----------------------------
   mc_cmd_parse() меняет общее состояние (зоны, уставки, журнал), поэтому
   разбирать команды прямо в USB-прерывании нельзя: Wi-Fi-задача зовёт ту же
   функцию из главного цикла. ISR копирует пакет, разбор — mc_usb_cmd_poll()
   в главном цикле, по одному в такт. */
static uint8_t  usb_cmd_buf[128];
static volatile uint16_t usb_cmd_len = 0u;
static volatile uint8_t  usb_cmd_pending = 0u;

void mc_usb_cmd_put(const uint8_t *buf, uint32_t len)
{
  if (usb_cmd_pending) return;          /* прошлый ещё не разобран */
  if (len > sizeof(usb_cmd_buf)) len = sizeof(usb_cmd_buf);
  memcpy(usb_cmd_buf, buf, len);
  usb_cmd_len = (uint16_t)len;
  usb_cmd_pending = 1u;
}

void mc_usb_cmd_poll(void)
{
  uint8_t tmp[128];
  uint16_t n;

  if (!usb_cmd_pending) return;
  n = usb_cmd_len;
  if (n > sizeof(tmp)) n = sizeof(tmp);
  memcpy(tmp, usb_cmd_buf, n);
  usb_cmd_pending = 0u;
  mc_cmd_parse(tmp, n);
}

void mc_init(void)
{
  stack_mark();     /* первым делом: дальше стек только растёт */
  /* Конфиг лежит в последней странице 128-КБ области. На настоящем
     F103C8 (64 КБ) такой страницы нет — обращения к ней дают HardFault.
     Размер flash — системный регистр 0x1FFFF7E0 (КБ). */
  flash_ok = (*(volatile uint16_t *)0x1FFFF7E0u >= 128u) ? 1u : 0u;
  if (flash_ok)
  {
    cfg_load();
    model_cfg_load();
    hunt_cfg_load();
  }
  /* --- Рабочая конфигурация ---------------------------------------------
     Если в конфиге ещё нет новых полей режима (старая запись), один раз
     ставим дефолты SP1/230/UO1 и защитные TE/ME, затем сохраняем. Дальше
     SP0/SP1/SP2, UV и UO живут в конфиге и переживают перезагрузку. */
  if (!cfg_mode_valid)
  {
    line_voltage     = 230u;
    spd_src          = 1u;
    mc_u_force_calc  = 1u;
    thermal_enable   = 1u;
    max_enable       = 1u;
    if (flash_ok) mc_cfg_save_req = 1u;   /* миграция один раз */
  }
  calx_load();      /* калиброванная модель, если сохранена и валидна */

  /* TIM2 — счётчик 1 МГц с прерыванием переполнения (расширение до 32 бит) */
  __HAL_RCC_TIM2_CLK_ENABLE();
  TIM2->PSC  = 71;
  TIM2->ARR  = 0xFFFF;
  TIM2->EGR  = TIM_EGR_UG;
  TIM2->SR   = 0;
  TIM2->DIER = TIM_DIER_UIE;
  TIM2->CR1  = TIM_CR1_CEN;
  HAL_NVIC_SetPriority(TIM2_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(TIM2_IRQn);

  /* Кнопка PB4 — вход с подтяжкой, активный LOW (обрыв провода = ВЫКЛ) */
  __HAL_RCC_GPIOB_CLK_ENABLE();
  GPIO_InitTypeDef g = {0};
  g.Pin  = GPIO_PIN_4;
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &g);

  /* ПРИОРИТЕТЫ ПРЕРЫВАНИЙ. Раньше у всех стоял 0 и они конкурировали:
     USB мог задержать фронт энкодера и исказить измерение скорости.
       0 — энкодер (точность измерения времени важнее всего)
       1 — TIM2 overflow
       2 — DMA АЦП
       3 — USB (самый терпеливый) */
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 2, 0);
  HAL_NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 3, 0);

  mc_inverter_on = 0;
  btn_raw_prev = 1;
  start_prev = 0u;
  mc_trip = TRIP_NONE;
  mc_armed = 0;          /* после подачи питания выход заперт до UL1 */
  control_reset(4);

  ramp_last_us  = mc_us();
  telem_last_us = mc_us();
  start_tick    = HAL_GetTick();

  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)mc_adc_buf, ADC_BUF_LEN);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  __HAL_TIM_MOE_ENABLE(&htim1);
  pwm_apply(0);

  /* Разрешить прерывание аппаратного срыва. NVIC уже разрешён в Msp, но
     без бита BIE в TIM1->DIER таймер не выставит запрос вообще: железо
     погасит ключ, а прошивка об этом не узнает — trip останется 0,
     светодиод не мигнёт кодом 700, а регулятор накрутит интеграл в
     закрытый выход (при снятии аварии — бросок тока). */
  __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_BREAK);

  /* Мост телеметрии в Wi-Fi модуль (USART3 + DMA). Ставится последним,
     чтобы основной контур уже был поднят; если модуль не подключён или
     не запитан — просто молчит, на управление не влияет. */
  mc_wifi_init();
}
