/**
  ******************************************************************************
  * @file    mc.h
  * @brief   Ядро контроллера ДПТ: измерение, каскадное управление, защиты,
  *          конфигурация во Flash, телеметрия.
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
  *  ЧТО ИЗМЕНЕНО — АЛГОРИТМ И СТРУКТУРА:
  *    1. Каскадное управление: внешний контур скорости задаёт УСТАВКУ ТОКА,
  *       внутренний контур тока задаёт ШИМ. Ограничение момента становится
  *       обычным клипом уставки тока, режимы 0/1/2/3 больше не дублируют
  *       логику регулятора.
  *    2. Обработка половины буфера АЦП (half/full callback) — снята гонка
  *       DMA с расчётом.
  *    3. Скорость: M/T-метод + потолок по времени с последнего фронта, с
  *       затуханием к нулю. Замирание rpm при остановке вала исключено.
  *    4. Все интеграторы с back-calculation анти-виндапом по фактическому ШИМ.
  *    5. Защёлки защит с явной причиной, быстрый пик по каждому отсчёту
  *       АЦП (2.9 мс вместо 40 мс).
  *    6. Запись Flash вынесена из прерывания USB в главный цикл.
  *    7. IWDG + сторож контура управления.
  ******************************************************************************
  */

#ifndef MC_H
#define MC_H

#include <stdint.h>

/* ==========================================================================
 *  1. КОНСТАНТЫ ЖЕЛЕЗА
 * ========================================================================== */

#define ADC_CH_N        6u
/* 42 набора вместо 64 — чтобы период полубуфера остался прежним при
   шести каналах. АЦП тактируется 12 МГц, преобразование 26 тактов =
   2.167 мкс; полублок = 21 набор x 6 каналов = 126 преобразований =
   273 мкс (было 32 x 4 = 128 = 277 мкс). Иначе контур скорости и тока
   замедлился бы в 1.5 раза при прежней настройке. */
#define ADC_SETS        42u
#define ADC_BUF_LEN     (ADC_SETS * ADC_CH_N)
#define ADC_HALF_SETS   (ADC_SETS / 2u)
#define ADC_FULL        4095

#define BLOCK_DT_US     273u    /* полубуфер: 21 набор x 6 каналов x 26 тактов / 12 МГц */

#define PWM_ARR         2400u   /* 30 кГц при 72 МГц */
#define PWM_MAX         900     /* промилле: 90 % максимального заполнения */

#define ENC_PPR         60u     /* импульсов на оборот */
#define RPM_MAX         6000
#define RPM_MIN         30      /* было 100 — для намотки нужно ниже */

/* Предел коэффициентов контура СКОРОСТИ (KP/KI/KD и зоны P/I/D).
   10000 — вдвое выше прежних 5000: на 370 Вт упор в 5000 не давал
   отработать просадку. Тип int32_t, расчёт через int64_t — запас есть.
   Контур тока (CP/CI) остаётся на 5000, у него своя шкала. */
#define MC_PID_MAX      10000

/* --- Пересчёт тока. Шунт 0.082 Ом, ACPL-C790 x8.2, Vref 3.3 В, 12 бит.
       1 А -> 82 мВ -> 672 мВ -> 834 отсчёта. */
#define I_CNT_PER_A     834
#define CURRENT_LIMIT   1668                 /* 2.00 А — для намотки нужен момент */

/* --- Тепловая оценка обмотки (модель, не датчик) -------------------------
   R(T) = R0·(1 + 0.004·(T − 25)). Потери = I²R + щётки, дальше тепловая
   модель первого порядка. Константы черновые: после прогона с термопарой
   их можно уточнить, не меняя код. */
#define TH_R0_MOHM      6000     /* сопротивление обмотки при 25 °C, мОм */
#define TH_ALPHA_X1000  4        /* 0.4 %/°C для меди */
#define TH_T_AMB_C      25       /* температура среды, °C */
#define TH_C_TH         400      /* теплоёмкость обмотки, Дж/К */
#define TH_R_TH_X100    200      /* тепловое сопротивление, 0.01 К/Вт (2 К/Вт) */
#define TH_BRUSH_MV     2000     /* падение на щётках, мВ */

/* ==========================================================================
 *  ТЯГОВЫЙ РЕЖИМ (управление моментом)
 *  Ток задаётся ручкой PA3 напрямую, контур скорости отключён.
 *  Обороты — свободная величина, их определяет баланс момента и нагрузки.
 * ========================================================================== */
#define TQ_CAP_DEF      1500u   /* потолок оборотов — низкий по умолчанию */
#define TQ_BAND_DEF     300u    /* полоса плавного сброса тока до потолка  */
#define TQ_DZ_DEF       40u     /* мёртвая зона ручки, отсчёты АЦП        */
#define TQ_RATE_DEF     15u     /* темп набора тока, отсчёты за 40 мс     */
#define TQ_FLOOR_DEF    0u      /* ток трогания, 0 = выключено            */
#define TQ_HOLD_DEF     0u      /* таймаут стоянки под током, мс; 0 = off */

/* ==========================================================================
 *  2. ТЕМП РАБОТЫ КОНТУРОВ
 *
 *  Один набор из 4 каналов ~8.7 мкс -> половина буфера (32 набора) ~0.28 мс.
 *    - контур тока и защиты      : каждый тик, ~3.6 кГц
 *    - контур скорости           : каждый 16-й тик, ~225 Гц
 *    - рампа уставки и soft-start: строго 40 мс, чтобы смысл команд
 *                                  SS/RU/RD остался прежним
 *    - телеметрия                : 40 мс, как раньше (ПК-софт не трогаем)
 * ========================================================================== */
#define SPEED_LOOP_DIV      16u
/* Настраиваемые фильтры и делитель контура (команды FR/FD/SL):
   FR<n> — сдвиг фильтра оборотов (1..4), FD<n> — сдвиг фильтра D (1..4),
   SL<n> — делитель контура скорости (1..32, заводское 16). */
extern volatile uint32_t rpm_filt_shift;
extern volatile uint32_t derr_filt_shift;
extern volatile uint32_t speed_loop_div;
/* EW<мкс> — целевое окно усреднения периода энкодера (1000..60000).
   60000 — прежнее поведение (окно ~60 мс, полный оборот на высоких),
   6000  — один-два периода: минимум задержки измерения оборотов. */
extern volatile uint32_t enc_win_us;
#define RAMP_PERIOD_US      40000u
#define TELEM_PERIOD_US    100000u   /* 10 Гц: панели хватает, канал разгружен */
/* Максимальная длина кадра телеметрии — ОДИН размер для всех буферов:
   sbuf в mc.c и tx_buf в mc_wifi.c. Кадр реально доходит до ~1200 Б
   (профиль + 7-значные счётчики), поэтому 1024 не хватало: Wi-Fi молча
   выбрасывал кадр, и панель писала «STM молчит» (03.12.2026). */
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
  TRIP_HW        = 11, /* TIM1_BKIN: аппаратный срыв по компаратору шунта */
  TRIP_STALL     = 12  /* SP1: стол не снят попыткой     — защёлка */
} mc_trip_t;

#define OVERLOAD_RETRY_MS   1000u
#define START_LIMIT_TIME_MS 2000u   /* окно полного порога тока после пуска */
#define START_PWM_MAX_PCT   30u     /* потолок ШИМ на старте, % от PWM_MAX  */
#define START_PWM_TIME_MS   800u
#define THERMAL_MAX_LIMIT   10000000u
#define ENC_FAULT_MS        3000u   /* ШИМ есть, отклика нет -> обрыв датчика */
#define ENC_TIMEOUT_US      300000u /* нет фронтов -> обороты строго 0        */
#define ENC_MIN_PULSE_US    50u     /* короче — дребезг                       */
#define ENC_MIN_WIDTH_US    15u     /* импульс уже — помеха, не прорезь      */
#define ENC_USE_CENTER      1       /* 1 = по центрам прорезей, 0 = старый   */
#define BTN_DEB_MS          30u

/* ==========================================================================
 *  4. ПУБЛИЧНОЕ СОСТОЯНИЕ (читает телеметрия, правят команды USB)
 * ========================================================================== */

/* --- задание и измерение --- */
extern volatile int32_t  mc_rpm_meas;
extern volatile uint8_t  spd_src;     /* 0 энкодер, 1 модель, 2 авто */
extern volatile uint8_t  spd_act;     /* что реально работает сейчас */
void mc_hunt_reset(void);
extern volatile uint8_t  sp1_hunt_enable;  /* HV1 — автомат восстановления после раскачки */
#define SP1_HUNT_CFG_N 22u
enum {
  SP1_HCFG_MIN_RPM = 0, SP1_HCFG_STABLE_MS, SP1_HCFG_WINDOW_MS,
  SP1_HCFG_EDGES, SP1_HCFG_PEAK_ERR_RPM, SP1_HCFG_RAMP_DOWN,
  SP1_HCFG_STOP_MODEL_RPM, SP1_HCFG_STOP_ENC_RPM, SP1_HCFG_STOP_DUTY,
  SP1_HCFG_STOP_HOLD_MS, SP1_HCFG_STOP_TIMEOUT_MS, SP1_HCFG_FIRST_DELAY_MS,
  SP1_HCFG_KICK_PCT, SP1_HCFG_KICK_MS, SP1_HCFG_ATTEMPTS,
  SP1_HCFG_RETRY_PAUSE_MS, SP1_HCFG_RESTART_TIMEOUT_MS,
  SP1_HCFG_POST_START_MS, SP1_HCFG_RESTART_LIMIT,
  SP1_HCFG_RESTART_WINDOW_MS, SP1_HCFG_RESTART_I_PCT, SP1_HCFG_HV
};
extern volatile uint32_t sp1_hunt_cfg[SP1_HUNT_CFG_N];
uint8_t mc_hunt_cfg_set(uint8_t index, uint32_t value);
void mc_hunt_cfg_defaults(void);
extern volatile uint8_t  mc_hunt_dump_req;
extern volatile uint8_t  mc_cfg_save_out;
extern volatile uint32_t mc_cfg_save_crc;
extern volatile uint16_t mc_model_kp_pm;      /* модельный режим: множители, промилле */
extern volatile uint16_t mc_model_ki_pm;
extern volatile uint16_t mc_model_kd_pm;
extern volatile uint8_t  mc_model_freeze_scale;  /* 1 — est_scale не подстраивать */
extern volatile uint8_t  mc_model_ripple_off;    /* 1 — ripple не трогает kp/kd */
extern volatile uint8_t  mc_model_ff_off;        /* 1 — без прямой связи по току */
extern volatile uint8_t  mc_model_tab_sel;       /* 0 — фабричная таблица, 1 — калиброванная */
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
/* --- коэффициенты контура тока (промилле) — НОВОЕ, команды CP/CI --- */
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
/* --- Датчик напряжения AMC1311 (PB0/PB1) --- */
extern volatile int32_t mc_u_raw;
extern volatile int32_t mc_u_dv;
extern volatile uint8_t mc_u_ok;   /* датчик жив и в диапазоне (для телеметрии) */
extern volatile uint8_t mc_u_force_calc; /* 1 — модель на расчёте (UO1), 0 — датчик (UO0) */
extern volatile uint32_t u_scale_pm;     /* UK: перевод измеренных вольт в шкалу модели, промилле */
extern volatile int32_t  u_hi_dv;        /* UH: потолок по измеренному U, дВ (0 — выкл.) */
extern volatile uint16_t est_tau_u_ms;   /* EU: постоянная времени фильтра U, мс (только RAM) */
extern volatile uint16_t est_tau_i_ms;   /* EI: постоянная времени фильтра I, мс (только RAM) */
extern volatile float    mc_w_sensor;    /* вес датчика в слиянии, 0…1 (диагностика) */
extern volatile uint8_t  mc_fast_dump_req; /* FT: выдать быстрый след срыва */
extern volatile uint8_t  mc_cfg_dump_req;  /* CF: выдать текущие параметры модели */
extern volatile uint8_t  mc_coast_fast;    /* ED: 1 — быстрое забывание оценки на выбеге (0.7 с), 0 — 2 с */
extern volatile int32_t mc_temp_x10;  /* оценка температуры обмотки, 0.1 °C */
extern volatile int32_t mc_r_mohm;    /* оценка сопротивления обмотки, мОм */
extern volatile int32_t mc_p_loss;    /* мощность потерь в обмотке, Вт */

/* Модель SP1 как текст: точки (ток, kФ) + R. MC_MODEL_NPTS пар (i,k). */
#define MC_MODEL_NPTS   5u
uint8_t mc_model_set(const uint16_t *i_ma, const int32_t *k_uv, uint32_t r_mohm);
void    mc_model_erase(void);
void mc_u_zero(void);
void mc_u_span(int32_t millivolts);
void mc_zones_work(void);
void mc_zones_fix(void);

/* --- режимы --- */
extern volatile uint8_t  json_mode;
extern volatile uint8_t  current_prot_mode;
extern volatile uint8_t  pid_auto;
extern volatile uint8_t  pid_ripple;
extern volatile uint8_t  torque_limit;
extern volatile uint8_t  thermal_enable;
extern volatile uint8_t  max_enable;
extern volatile uint8_t  hw_enable;     /* аппаратная защита BKIN */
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
extern volatile uint32_t line_voltage;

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
extern volatile uint8_t  mc_cal_start_req;   /* AT: начать автонастройку */
extern volatile uint8_t  mc_cal_abort_req;   /* AX: прервать             */
extern volatile uint8_t  mc_cal_save_req;    /* AS: сохранить модель     */
extern volatile uint8_t  mc_cal_dump_req;    /* AR: отчёт                */
uint8_t  mc_cal_busy(void);                  /* 1 = идёт сбор, режим зафиксирован */
extern volatile uint8_t  mc_trip_log_req;   /* запрос журнала аварий (EL) */

/* ==========================================================================
 *  КОЛЬЦЕВАЯ ТРАССИРОВКА КОНТУРА (команда TD)
 *
 *  Зачем: телеметрия идёт 10 раз в секунду, а разбирать нужно колебания с
 *  периодом 100..300 мс — в кадре 10 Гц от них остаются две-три точки.
 *  Здесь пишется КАЖДЫЙ вызов контура скорости, то есть 225 отсчётов в
 *  секунду; кольцо на 256 отсчётов — это 1.14 с записи.
 *
 *  Структура занимает ровно 16 байт (8 полей по 2), кольцо — 4 КБ RAM.
 *  Поля: напряжение на двигателе (В), ток и уставка тока (0.01 А),
 *  обороты оценки, энкодера и ИЗМЕРЕННЫЕ (то, что видит ПИД), задание
 *  (об/мин), скважность (промилле). Без измеренных оборотов нельзя
 *  отделить выход ПИД от прямой связи и от ограничителя скорости уставки.
 *
 *  ВАЖНО: выгрузка идёт ТОЛЬКО в USB CDC (строки "T,..."), в Wi-Fi мост
 *  она не попадает вообще — панель ESP разбирает поток JSON и на
 *  посторонних строках ловит битые кадры.
 * ========================================================================== */
/* Трасса TD: 256 записей не влезали в RAM вместе с двумя каналами
   датчика напряжения (нужно +256 Б под буфер АЦП). 128 записей дают
   окно ~0.57 с вместо 1.14 — для формы сигнала достаточно. */
#define LOOP_TRACE_N   128u

typedef struct
{
  int16_t  u;       /* напряжение на двигателе, В   */
  int16_t  i;       /* измеренный ток, 0.01 А       */
  int16_t  w_est;   /* оценка модели, об/мин        */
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
uint32_t mc_get_adc_overrun(void);
int32_t  mc_get_enc_spread_pct(void);
uint32_t mc_get_enc_duty(void);
uint32_t mc_get_enc_glitch(void);
uint32_t mc_get_enc_good(void);
void     mc_speed_ref_reset(void);   /* сброс памяти контура при смене источника (SP) */
uint32_t mc_stack_used(void);        /* фактический максимум стека, байт */

extern volatile uint16_t mc_adc_buf[ADC_BUF_LEN];

#endif /* MC_H */