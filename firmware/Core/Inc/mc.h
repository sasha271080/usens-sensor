/**
  ******************************************************************************
  * @file    mc.h
  * @brief   Ядро контроллера ДПТ (облегчённая прошивка, ТОЛЬКО ЭНКОДЕР / SP0):
  *          измерение, каскадное управление, защиты, конфигурация во Flash,
  *          телеметрия.
  *
  *  РАСПИНОВКА И ПЕРИФЕРИЯ (итоговая плата):
  *    PA0  ADC1_IN0  датчик тока ACPL-C790 Vout+   \ дифференциальная пара
  *    PA1  ADC1_IN1  датчик тока ACPL-C790 Vout-   / (шунт 0.082 Ом, x8.2)
  *    PA2  ADC1_IN2  переменный резистор — задание оборотов
  *    PA3  ADC1_IN3  переменный резистор — задание тока (момента)
  *    PB5  EXTI5     энкодер, 60 имп/оборот, внешний pull-up 10k,
  *                   прерывание по ОБОИМ фронтам (метод центров прорезей)
  *    PB4  GPIO in   кнопка ВКЛ/ВЫКЛ, активный LOW (обрыв = ВЫКЛ)
  *    PC13 GPIO out  светодиод Blue Pill (0 = горит)
  *    PA8  TIM1_CH1  ШИМ 30 кГц на драйвер ключа
  *    PA6  TIM1_BKIN вход аппаратной защиты (компаратор шунта), активный LOW
  *    PA11/PA12      USB CDC (телеметрия и команды)
  *    TIM2           свободный счётчик 1 МГц -> расширен до 32 бит (мкс)
  *
  *  ЧТО УБРАНО ОТНОСИТЕЛЬНО ПОЛНОГО ПРОЕКТА usens:
  *    - режимы SP1 (модель) и SP2 (автомодель), выбор источника скорости;
  *    - оценщик/наблюдатель скорости (est_*, Калман, calc_u_dv, est_scale);
  *    - датчик напряжения AMC1311 и его АЦП-каналы PB0/PB1 (u_*);
  *    - автомодель/автонастройка (AT/AX/AR/AS/ML/MX, calx_*, CAL2).
  *  ОСТАВЛЕНО: контур скорости по энкодеру (SP0), контур тока, ШИМ,
  *    защиты (OC/PEAK/THERMAL/ENC/OVERSPEED/ISENS/ARM/HW/TQ_HOLD/COMM/WDG),
  *    разомкнутый контур (OL), тяговый режим (TQ), диагностика FT/TD/EL/ZD.
  ******************************************************************************
  */

#ifndef MC_H
#define MC_H

#include <stdint.h>

/* ==========================================================================
 *  1. КОНСТАНТЫ ЖЕЛЕЗА
 * ========================================================================== */

#define ADC_CH_N        4u
/* 64 набора по 4 канала = 128 преобразований на полублок = 277 мкс.
   Датчик напряжения AMC1311 (каналы 5,6) удалён — вернулись к 4 каналам. */
#define ADC_SETS        64u
#define ADC_BUF_LEN     (ADC_SETS * ADC_CH_N)
#define ADC_HALF_SETS   (ADC_SETS / 2u)
#define ADC_FULL        4095

#define BLOCK_DT_US     277u    /* полубуфер: 32 набора x 4 канала x 26 тактов / 12 МГц */

#define PWM_ARR         2400u   /* 30 кГц при 72 МГц */
#define PWM_MAX         900     /* промилле: 90 % максимального заполнения */

#define ENC_PPR         60u     /* импульсов на оборот */
#define RPM_MAX         6000
#define RPM_MIN         30      /* было 100 — для намотки нужно ниже */

/* Предел коэффициентов контура СКОРОСТИ (KP/KI/KD и зоны P/I/D). */
#define MC_PID_MAX      10000

/* --- Пересчёт тока. Шунт 0.082 Ом, ACPL-C790 x8.2, Vref 3.3 В, 12 бит.
       1 А -> 82 мВ -> 672 мВ -> 834 отсчёта. */
#define I_CNT_PER_A     834
#define CURRENT_LIMIT   1668                 /* 2.00 А — для намотки нужен момент */

/* --- Тепловая оценка обмотки (модель, не датчик) -------------------------
   R(T) = R0·(1 + 0.004·(T − 25)). Потери = I²R + щётки, дальше тепловая
   модель первого порядка. R обмотки берётся из TH_R0_MOHM (заводской). */
#define TH_R0_MOHM      6000     /* сопротивление обмотки при 25 °C, мОм */
#define TH_ALPHA_X1000  4        /* 0.4 %/°C для меди */
#define TH_T_AMB_C      25       /* температура среды, °C */
#define TH_C_TH         400      /* теплоёмкость обмотки, Дж/К */
#define TH_R_TH_X100    200      /* тепловое сопротивление, 0.01 К/Вт (2 К/Вт) */
#define TH_BRUSH_MV     2000     /* падение на щётках, мВ */

/* ==========================================================================
 *  ТЯГОВЫЙ РЕЖИМ (управление моментом)
 *  Ток задаётся ручкой PA3 напрямую, контур скорости отключён.
 * ========================================================================== */
#define TQ_CAP_DEF      1500u   /* потолок оборотов — низкий по умолчанию */
#define TQ_BAND_DEF     300u    /* полоса плавного сброса тока до потолка  */
#define TQ_DZ_DEF       40u     /* мёртвая зона ручки, отсчёты АЦП        */
#define TQ_RATE_DEF     15u     /* темп набора тока, отсчёты за 40 мс     */
#define TQ_FLOOR_DEF    0u      /* ток трогания, 0 = выключено            */
#define TQ_HOLD_DEF     0u      /* таймаут стоянки под током, мс; 0 = off */

/* ==========================================================================
 *  2. ТЕМП РАБОТЫ КОНТУРОВ
 *    - контур тока и защиты      : каждый тик, ~3.6 кГц
 *    - контур скорости           : каждый speed_loop_div-й тик, ~225 Гц
 *    - рампа уставки и soft-start: строго 40 мс (SS/RU/RD)
 *    - телеметрия                : 100 мс
 * ========================================================================== */
#define SPEED_LOOP_DIV      16u
/* FR<n> — сдвиг фильтра оборотов (1..4), FD<n> — сдвиг фильтра D (1..4),
   SL<n> — делитель контура скорости (1..32, заводское 16). */
extern volatile uint32_t rpm_filt_shift;
extern volatile uint32_t derr_filt_shift;
extern volatile uint32_t speed_loop_div;
/* EW<мкс> — целевое окно усреднения периода энкодера (1000..60000). */
extern volatile uint32_t enc_win_us;
#define RAMP_PERIOD_US      40000u
#define TELEM_PERIOD_US    100000u   /* 10 Гц */
/* Максимальная длина кадра телеметрии — ОДИН размер для всех буферов:
   sbuf в mc.c и tx_buf в mc_wifi.c. */
#define TELEM_FRAME_MAX    1440u

/* ==========================================================================
 *  3. ЗАЩИТЫ
 * ========================================================================== */
typedef enum
{
  TRIP_NONE      = 0,
  TRIP_OC        = 1,  /* длительная перегрузка (авторестарт в режиме 0) */
  TRIP_PEAK      = 2,  /* мгновенный пик (ME1)          — защёлка */
  TRIP_THERMAL   = 3,  /* I^2t, тепловая модель (TE1)   — защёлка */
  TRIP_ENC       = 4,  /* нет отклика энкодера под ШИМ  — защёлка */
  TRIP_OVERSPEED = 5,  /* разгон выше RPM_MAX + 20 %    — защёлка */
  TRIP_TQ_HOLD   = 6,  /* стоянка под током в тяге      — защёлка */
  TRIP_ISENS     = 7,  /* датчик тока недостоверен      — защёлка */
  TRIP_ARM       = 8,  /* обрыв якоря / щёток           — защёлка */
  TRIP_COMM      = 9,  /* потеря связи при работе от ПК — защёлка */
  TRIP_WDG       = 10, /* был сброс по watchdog         — защёлка */
  TRIP_HW        = 11  /* TIM1_BKIN: аппаратный срыв по компаратору шунта */
} mc_trip_t;

#define OVERLOAD_RETRY_MS   1000u
#define START_LIMIT_TIME_MS 2000u   /* окно полного порога тока после пуска */
#define START_PWM_MAX_PCT   30u     /* потолок ШИМ на старте, % от PWM_MAX  */
#define START_PWM_TIME_MS   800u
#define THERMAL_MAX_LIMIT   10000000u
#define ENC_FAULT_MS        500u    /* мин. порог возраста фронта (обрыв)     */
#define ENC_FAST_FAULT_MS   300u    /* быстрый TRIP_ENC при насыщении контура */
#define ENC_PERIOD_FACTOR_X10 25u   /* порог = 2.5 × последний принятый период */
#define ENC_PERIOD_MAX_MS   5000u   /* предел периода для порога (0.5 об/мин) */
#define ENC_TIMEOUT_US      300000u /* нет фронтов -> обороты строго 0        */
#define ENC_MIN_PULSE_US    50u     /* короче — дребезг                       */
#define ENC_MIN_WIDTH_US    15u     /* импульс уже — помеха, не прорезь      */
#define ENC_MOVE_RPM        30u     /* выше — считаем, что привод реально ехал */
#define ENC_STALL_RPM       10u     /* ниже — нет вращения                      */
#define ENC_START_CONFIRM_MS 1500u  /* пуск не подтверждён: нет хода за это время */
#define ENC_USE_CENTER      1       /* 1 = по центрам прорезей, 0 = старый   */
#define BTN_DEB_MS          30u

/* ==========================================================================
 *  4. ПУБЛИЧНОЕ СОСТОЯНИЕ (читает телеметрия, правят команды USB)
 * ========================================================================== */

/* --- задание и измерение --- */
extern volatile int32_t  mc_rpm_meas;   /* обороты контура (энкодер), об/мин */
extern volatile int32_t  mc_rpm_enc;    /* независимая цепочка энкодера       */
extern volatile int32_t  mc_rpm_set;
extern volatile int32_t  mc_i_meas;
extern volatile int32_t  mc_i_ref;
extern volatile uint32_t mc_duty;
extern volatile uint32_t mc_rms;
extern volatile uint32_t mc_peak;
extern volatile uint32_t mc_pot_raw;
extern volatile uint32_t mc_inverter_on;
extern volatile mc_trip_t mc_trip;

/* --- коэффициенты контура скорости (промилле) --- */
extern volatile int32_t pid_kp, pid_ki, pid_kd;
/* ручные коэффициенты — отдельно от действующих pid_kp/ki/kd */
extern volatile int32_t kp_user, ki_user, kd_user;
/* --- коэффициенты контура тока (промилле) — команды CP/CI --- */
extern volatile int32_t ci_kp, ci_ki;

/* --- нелинейный CP контура тока: команды NC, NT, NM --- */
extern volatile uint8_t  nc_en;
extern volatile uint32_t nc_thr;
extern volatile uint32_t nc_mul;

/* --- Таблица адаптивных коэффициентов по оборотам --- */
#define ZONES_N 6
extern int32_t zone_rpm[ZONES_N];
extern int32_t zone_kp[ZONES_N];
extern int32_t zone_ki[ZONES_N];
extern int32_t zone_kd[ZONES_N];
extern volatile uint8_t mc_zone_dump_req;
void mc_zones_default(void);
void mc_zones_work(void);
void mc_zones_fix(void);

/* --- Тепловая оценка обмотки --- */
extern volatile int32_t mc_temp_x10;  /* оценка температуры обмотки, 0.1 °C */
extern volatile int32_t mc_r_mohm;    /* оценка сопротивления обмотки, мОм */
extern volatile int32_t mc_p_loss;    /* мощность потерь в обмотке, Вт */

/* --- режимы --- */
extern volatile uint8_t  json_mode;
extern volatile uint8_t  current_prot_mode;
extern volatile uint8_t  pid_auto;
extern volatile uint8_t  pid_ripple;
extern volatile uint8_t  torque_limit;
extern volatile uint8_t  thermal_enable;
extern volatile uint8_t  max_enable;
extern volatile uint8_t  hw_enable;     /* аппаратная защита BKIN */
extern volatile uint8_t  enc_prot_enable;  /* EP — защита энкодера TRIP_ENC разрешена */
extern volatile uint32_t arm_delay_ms;   /* AD — авторазблокировка после старта, мс */
extern volatile uint8_t  inverter_sw;
extern volatile uint8_t  mc_armed;      /* UL — выход разрешён после старта */
extern volatile uint8_t  rpm_virt_sw;
extern volatile uint32_t rpm_virt;
/* рабочий диапазон оборотов (RL/RH) — сужает RPM_MIN..RPM_MAX */
extern volatile uint32_t rpm_lo, rpm_hi;

/* --- параметры --- */
extern volatile uint32_t current_limit;
extern volatile uint32_t current_limit_set;
extern volatile uint8_t  duty_lim_pct;   /* предел скважности, %, 0 = нет */
extern volatile uint32_t cl_min_abs;
extern volatile uint32_t pause_time_ms;
extern volatile uint32_t ss_step;
extern volatile uint32_t ramp_step_up;
extern volatile uint32_t ramp_step_down;

/* --- режим разомкнутого контура (отладка) --- */
extern volatile uint8_t  ol_mode;
extern volatile uint32_t ol_duty;
extern volatile uint8_t  ol_pot;

/* --- тяговый режим (управление моментом) --- */
extern volatile uint8_t  tq_mode;      /* 1 — момент с PA3 */
extern volatile uint32_t tq_rpm_cap;   /* TC — потолок об/мин        */
extern volatile uint32_t tq_band;      /* TB — полоса сброса, об/мин */
extern volatile uint32_t tq_dz;        /* TZ — мёртвая зона ручки    */
extern volatile uint32_t tq_rate;      /* TR — темп набора тока      */
extern volatile uint32_t tq_imax;      /* TM — свой предел тока      */
extern volatile uint32_t tq_floor;     /* TF — ток трогания          */
extern volatile uint32_t tq_hold_ms;   /* TS — таймаут стоянки       */

/* --- форсаж (наброс нагрузки) --- */
extern volatile uint32_t boost_time_ms;  /* BT — длительность форсажа, мс */

/* --- запрос сохранения во Flash (выполняется в главном цикле) --- */
extern volatile uint8_t  mc_cfg_save_req;
extern volatile uint8_t  mc_cfg_reset_req;
extern volatile uint8_t  mc_trip_log_req;   /* запрос журнала аварий (EL) */

/* --- диагностика: быстрый след срыва (FT) --- */
extern volatile uint8_t  mc_fast_dump_req;

/* ==========================================================================
 *  КОЛЬЦЕВАЯ ТРАССИРОВКА КОНТУРА (команда TD)
 *
 *  Структура занимает ровно 16 байт (8 полей по 2), кольцо — 2 КБ RAM.
 *  Поле w_est оставлено для совместимости формата строки "T,..." с ПК-софтом:
 *  в этой (энкодерной) прошивке модели нет, поле всегда 0.
 * ========================================================================== */
#define LOOP_TRACE_N   128u

typedef struct
{
  int16_t  u;       /* напряжение на двигателе, В (формула duty·UV), резерв */
  int16_t  i;       /* измеренный ток, 0.01 А       */
  int16_t  w_est;   /* резерв: модели нет, всегда 0 */
  int16_t  w_enc;   /* энкодер, об/мин              */
  int16_t  w_meas;  /* обороты для контура (ПИД), об/мин */
  int16_t  w_set;   /* задание, об/мин              */
  int16_t  iref;    /* уставка тока, 0.01 А         */
  uint16_t duty;    /* скважность, промилле         */
} LoopTrace_t;      /* sizeof == 16 */

extern volatile uint8_t mc_trace_dump_req;   /* TD — запрос выгрузки трассы */
void     mc_trace_arm(void);                 /* TD1 — взвести трассу на событие */


extern char     mc_cmd_log[4][20];
extern uint32_t mc_cmd_log_ms[4];
extern uint8_t  mc_cmd_log_pos;
extern volatile uint8_t mc_cmd_log_busy;

/* --- признак живой связи с ПК (обновляется в mc_cmd_parse) --- */
extern volatile uint32_t last_cmd_ms;

/* ==========================================================================
 *  5. API
 * ========================================================================== */

void     mc_init(void);
void     mc_tim2_overflow(void);
void     mc_enc_edge(void);
void     mc_adc_half(void);
void     mc_adc_full(void);
void     mc_task(void);
uint32_t mc_us(void);
void     mc_cfg_save(void);
void     mc_cfg_reset(void);
void     mc_trip_set_external(mc_trip_t t);   /* трип извне (watchdog) */
void     mc_hw_trip(void);                     /* TIM1_BKIN — аппаратный срыв */
uint32_t mc_led_pattern(void);
void     mc_cmd_parse(const uint8_t *buf, uint32_t len);
void     mc_usb_cmd_put(const uint8_t *buf, uint32_t len);  /* из USB-ISR */
void     mc_usb_cmd_poll(void);                             /* главный цикл */
void     mc_trip_reset(void);
void     mc_request_start(void);
uint32_t mc_get_adc_overrun(void);
int32_t  mc_get_enc_spread_pct(void);
uint32_t mc_get_enc_duty(void);
uint32_t mc_get_enc_glitch(void);
uint32_t mc_get_enc_good(void);
uint32_t mc_get_enc_age_us(void);      /* возраст последнего фронта, мкс   */
uint32_t mc_get_enc_period_us(void);   /* последний принятый период, мкс   */
uint32_t mc_get_enc_med_active(void);  /* 1 = работает медиана 3 периодов  */
uint32_t mc_get_enc_reason(void);      /* причина TRIP_ENC: 0/1/2/3        */
uint32_t mc_get_enc_gl(uint8_t k);     /* глитчи: 0 таймаут,1 короткий,2 ширина,3 антиглитч */
const char *mc_cmd_last(void);         /* последняя принятая STM32 строка (для поля kl) */
uint32_t mc_stack_used(void);        /* фактический максимум стека, байт */

extern volatile uint16_t mc_adc_buf[ADC_BUF_LEN];

#endif /* MC_H */
