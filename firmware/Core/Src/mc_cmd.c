/**
  ******************************************************************************
  * @file    mc_cmd.c
  * @brief   Разбор команд USB CDC.
  *
  *  ЧТО ИЗМЕНЕНО ПО СТРУКТУРЕ:
  *
  *  1. Раньше разбор был «лапшой» из 25 независимых if-ов по Buf[0]/Buf[1],
  *     которые проверялись ВСЕ и для каждой посылки. Побочный эффект: строка
  *     "RP" попадала и в ветку 'R','P', и в ветку Buf[0]=='P' (пауза), а
  *     одиночный символ длиной 1 читал Buf[1] за границей принятых данных.
  *     Теперь — точное сравнение префикса и один выход по первому совпадению.
  *
  *  2. Cfg_Save() больше НЕ вызывается из прерывания. Команда 'w' только
  *     поднимает флаг mc_cfg_save_req; запись идёт в главном цикле и лишь
  *     при остановленном двигателе.
  *
  *  3. Добавлены: RS (снять защёлку защиты), CP/CI (коэффициенты контура
  *     тока). Все старые команды сохранены буква-в-букву — софт на ПК
  *     менять не нужно.
  ******************************************************************************
  */

#include "main.h"
#include "mc.h"
#include "mc_wifi.h"
#include <string.h>

/* --- Журнал последних принятых строк: диагностика «кто шлёт RV».
       Кольцо на 4 записи, видно в телеметрии полем "kl". --- */
char     mc_cmd_log[4][20];
uint32_t mc_cmd_log_ms[4];
uint8_t  mc_cmd_log_pos = 0;
volatile uint8_t mc_cmd_log_busy = 0;   /* идёт запись в кольцо — не читать */

/* ==========================================================================
 *  Разбор беззнакового числа после префикса. Раньше парсер читал до *Len
 *  без проверки, что цифра вообще есть: "KP" без числа молча ставил 0 и
 *  убивал регулятор.
 * ========================================================================== */
static uint8_t parse_u32(const uint8_t *buf, uint32_t len, uint32_t skip, int32_t *out)
{
  if (len <= skip) return 0;
  int32_t v = 0;
  uint32_t digits = 0;
  for (uint32_t i = skip; i < len; i++)
  {
    if (buf[i] >= '0' && buf[i] <= '9')
    {
      v = v * 10 + (buf[i] - '0');
      digits++;
      if (v > 1000000) return 0;          /* мусор — не применяем */
    }
    else break;
  }
  if (digits == 0) return 0;
  *out = v;
  return 1;
}

static uint8_t match(const uint8_t *buf, uint32_t len, const char *pfx, uint32_t n)
{
  if (len < n) return 0;
  return (memcmp(buf, pfx, n) == 0) ? 1u : 0u;
}

/* ==========================================================================
 *  Точка входа: вызывается из CDC_Receive_FS
 * ========================================================================== */
void mc_cmd_parse(const uint8_t *buf, uint32_t len)
{
  int32_t v;
  last_cmd_ms = HAL_GetTick();   /* признак живой связи с ПК */

  /* --- отсекаем перевод строки, если терминал его добавил --- */
  while (len > 0 && (buf[len - 1] == '\r' || buf[len - 1] == '\n')) len--;
  if (len == 0) return;

  mc_cmd_log_busy = 1;
  mc_cmd_log_ms[mc_cmd_log_pos] = HAL_GetTick();
  {
    uint32_t k = (len < 19u) ? len : 19u;
    memcpy(mc_cmd_log[mc_cmd_log_pos], buf, k);
    mc_cmd_log[mc_cmd_log_pos][k] = 0;
  }
  mc_cmd_log_pos = (uint8_t)((mc_cmd_log_pos + 1) & 3u);
  mc_cmd_log_busy = 0;

  /* ====================== ДВУХБУКВЕННЫЕ КОМАНДЫ ======================
     Проверяются ПЕРВЫМИ: иначе "RP" перехватила бы однобуквенная ветка */

  /* ON действует только после разблокировки UL1: иначе кнопка «Пуск»
     молча включала бы выход в обход стартовой защёлки. */
  if (match(buf, len, "ON", 2)) { if (mc_armed && !mc_cal_busy()) inverter_sw = 1; return; }
  if (match(buf, len, "OF", 2)) { inverter_sw = 2; return; }
  if (match(buf, len, "HB", 2)) { if (!mc_cal_busy()) inverter_sw = 0; return; }

  /* UL1 / UL0 — разблокировать и снова заблокировать выход.
     При старте выход заперт: тумблер и ON не действуют, пока не придёт UL1.
     UL0 сразу возвращает инвертор в ручной режим и гасит выход. */
  if (match(buf, len, "UL", 2) && len >= 3)
  {
    if (buf[2] == '1') { if (!mc_cal_busy()) mc_armed = 1; }
    else               { mc_armed = 0; inverter_sw = 0; }
    return;
  }
  if (match(buf, len, "RP", 2)) { if (!mc_cal_busy()) rpm_virt_sw = 0; return; }

  /* PG — пинг от ПК. Ничего не делает: нужен только чтобы обновить
     last_cmd_ms в начале функции. Телеметрию прошивка отдаёт сама, без
     запросов, поэтому иначе признака живой связи у неё нет — TRIP_COMM
     срабатывал бы на исправном кабеле, пока человек ничего не трогает. */
  if (match(buf, len, "PG", 2)) return;

  /* RS — снять защёлку защиты (пик / I^2t / энкодер / разгон).
     НОВОЕ: раньше эти состояния снимались только сбросом питания. */
  if (match(buf, len, "RS", 2)) { if (!mc_cal_busy()) { mc_trip_reset(); mc_hunt_reset(); } return; }

  /* CF — ОПАСНО: сброс к заводским, стирание Flash-конфига и перезагрузка
     (main.c). Чтение параметров — командой CG, не CF. */
  if (match(buf, len, "CF", 2)) { if (!mc_cal_busy()) mc_cfg_reset_req = 1; return; }

  /* --- Автонастройка модели: флаги, работа — в главном цикле ---
     AT — начать, AX — прервать (PWM в ноль), AR — отчёт,
     AS — сохранить принятую модель (только после PASS, мотор стоит). */
  if (match(buf, len, "AT", 2)) { mc_cal_start_req = 1; return; }
  if (match(buf, len, "AX", 2)) { mc_cal_abort_req = 1; inverter_sw = 2; return; }
  if (match(buf, len, "AR", 2)) { mc_cal_dump_req  = 1; return; }
  if (match(buf, len, "AS", 2)) { mc_cal_save_req  = 1; return; }
  /* MD — выгрузить модель (тот же отчёт, что AR: в нём поле mdl).
     Только ровно «MD»: MD<число> — это kd модели (профиль MK/MI/MD),
     поэтому проверяем длину, а не префикс.
     MX — стереть модель и вернуть заводскую таблицу. */
  if (len == 2 && match(buf, len, "MD", 2)) { mc_cal_dump_req  = 1; return; }
  if (len == 2 && match(buf, len, "MX", 2)) { mc_model_erase(); return; }
  /* ML<10 чисел>,<R мОм> — загрузить модель: пары (ток, kФ) и R.
     Пример: ML300,7200,450,9800,600,12500,750,15400,900,18200,24000
     Разбор строгий: ровно 11 полей, каждое 1…7 цифр, только запятые —
     без пропуска «мусора», чтобы 30-значное число не завернулось в uint32. */
  if (match(buf, len, "ML", 2) && len > 2)
  {
    uint32_t mvals[2u * MC_MODEL_NPTS + 1u];
    uint32_t nv = 0u, x = 0u, digs = 0u;
    uint8_t okp = 1u;
    for (uint32_t i = 2u; i <= len && okp; i++)
    {
      uint8_t c = (i < len) ? buf[i] : (uint8_t)',';
      if (c == ',')
      {
        if (digs == 0u || nv >= (2u * MC_MODEL_NPTS + 1u)) { okp = 0u; break; }
        mvals[nv++] = x;
        x = 0u;
        digs = 0u;
      }
      else if (c >= '0' && c <= '9')
      {
        if (++digs > 7u) { okp = 0u; break; }
        x = x * 10u + (uint32_t)(c - '0');
      }
      else { okp = 0u; break; }
    }
    if (okp && nv == 2u * MC_MODEL_NPTS + 1u)
    {
      uint16_t im[MC_MODEL_NPTS];
      int32_t  kv[MC_MODEL_NPTS];
      for (uint32_t i = 0; i < MC_MODEL_NPTS; i++)
      {
        im[i] = (uint16_t)mvals[2u * i];
        kv[i] = (int32_t)mvals[2u * i + 1u];
      }
      mc_model_set(im, kv, mvals[2u * MC_MODEL_NPTS]);
    }
    return;
  }

  /* WE1/WE0 — включить/выключить мост телеметрии в Wi-Fi модуль.
     По умолчанию включён (wifi_enable=1). Выключение останавливает
     и передачу кадров, и приём команд с беспроводного порта. */
  if (match(buf, len, "WE", 2) && len >= 3) { if (mc_cal_busy()) return; wifi_enable = (buf[2] == '1'); return; }

  if (match(buf, len, "TE", 2) && len >= 3) { if (!mc_cal_busy()) thermal_enable = (buf[2] == '1'); return; }
  if (match(buf, len, "ME", 2) && len >= 3) { if (!mc_cal_busy()) max_enable     = (buf[2] == '1'); return; }
  if (match(buf, len, "HW", 2) && len >= 3) { if (!mc_cal_busy()) hw_enable      = (buf[2] == '1'); return; }
  /* Модельный режим: отдельные коэффициенты (промилле от базовых) и заморозка
     адаптаций. MK250 MI0 MD0 MF1 MR1 MQ1 — диагностический профиль P-only. */
  if (match(buf, len, "MK", 2) && parse_u32(buf, len, 2, &v)) { if (mc_cal_busy()) return; if (v >= 0 && v <= 2000) mc_model_kp_pm = (uint16_t)v; return; }
  if (match(buf, len, "MI", 2) && parse_u32(buf, len, 2, &v)) { if (mc_cal_busy()) return; if (v >= 0 && v <= 2000) mc_model_ki_pm = (uint16_t)v; return; }
  if (match(buf, len, "MD", 2) && parse_u32(buf, len, 2, &v)) { if (mc_cal_busy()) return; if (v >= 0 && v <= 2000) mc_model_kd_pm = (uint16_t)v; return; }
  if (match(buf, len, "MF", 2) && len >= 3) { if (mc_cal_busy()) return; mc_model_freeze_scale = (buf[2] == '1'); return; }
  if (match(buf, len, "MR", 2) && len >= 3) { if (mc_cal_busy()) return; mc_model_ripple_off   = (buf[2] == '1'); return; }
  if (match(buf, len, "MQ", 2) && len >= 3) { if (mc_cal_busy()) return; mc_model_ff_off       = (buf[2] == '1'); return; }
  /* MT0/MT1 — таблица kФ: 0 — заводская (сравнение с рабочей прошивкой),
     1 — калиброванная из Flash. */
  if (match(buf, len, "MT", 2) && len >= 3) { if (mc_cal_busy() || mc_inverter_on) return; mc_model_tab_sel = (buf[2] == '1') ? 1u : 0u; return; }
  /* FT — выдать быстрый след срыва (32 отсчёта по ~2.2 мс), кадр ft. */
  if (match(buf, len, "FT", 2)) { mc_fast_dump_req = 1u; return; }
  /* CG — выдать текущие EU/EI/UK/UH/CL/ED/MT/UO кадром cfg.
     Отдельный код: CF занят сбросом настроек (см. выше). */
  if (match(buf, len, "CG", 2)) { mc_cfg_dump_req = 1u; return; }
  /* HG — выдать профиль автомата кадром hg[22]. */
  if (match(buf, len, "HG", 2) && len == 2) { mc_hunt_dump_req = 1u; return; }
  /* HS<индекс>,<значение> — изменить профиль в RAM (сохранение — w). */
  if (match(buf, len, "HS", 2) && len > 3)
  {
    uint32_t idx = 0u, val = 0u;
    uint32_t seen = 0u, idxd = 0u, vald = 0u, okp = 1u;
    for (uint32_t i = 2u; i < len; i++)
    {
      uint8_t c = buf[i];
      if (c == ',' && !seen) { seen = 1u; continue; }
      if (c < '0' || c > '9') { okp = 0u; break; }
      if (!seen)
      {
        if (++idxd > 2u) { okp = 0u; break; }
        idx = idx * 10u + (uint32_t)(c - '0');
      }
      else
      {
        if (++vald > 7u) { okp = 0u; break; }
        val = val * 10u + (uint32_t)(c - '0');
      }
    }
    if (okp && seen && idxd && vald && idx < SP1_HUNT_CFG_N)
    {
      uint8_t valid = 0u;
      switch (idx)
      {
        case SP1_HCFG_MIN_RPM:          valid = (val >= 100u && val <= 10000u); break;
        case SP1_HCFG_STABLE_MS:        valid = (val <= 600000u); break;
        case SP1_HCFG_WINDOW_MS:        valid = (val >= 100u && val <= 3600000u); break;
        case SP1_HCFG_EDGES:            valid = (val >= 1u && val <= 100u); break;
        case SP1_HCFG_PEAK_ERR_RPM:     valid = (val <= 5000u); break;
        case SP1_HCFG_RAMP_DOWN:        valid = (val >= 1u && val <= 1000u); break;
        case SP1_HCFG_STOP_MODEL_RPM:   valid = (val <= 2000u); break;
        case SP1_HCFG_STOP_ENC_RPM:     valid = (val <= 2000u); break;
        case SP1_HCFG_STOP_DUTY:        valid = (val <= 1000u); break;
        case SP1_HCFG_STOP_HOLD_MS:     valid = (val <= 60000u); break;
        case SP1_HCFG_STOP_TIMEOUT_MS:  valid = (val <= 3600000u); break;
        case SP1_HCFG_FIRST_DELAY_MS:   valid = (val <= 3600000u); break;
        case SP1_HCFG_KICK_PCT:         valid = (val >= 1u && val <= 100u); break;
        case SP1_HCFG_KICK_MS:          valid = (val >= 50u && val <= 60000u); break;
        case SP1_HCFG_ATTEMPTS:         valid = (val >= 1u && val <= 10u); break;
        case SP1_HCFG_RETRY_PAUSE_MS:   valid = (val <= 3600000u); break;
        case SP1_HCFG_RESTART_TIMEOUT_MS: valid = (val >= 100u && val <= 3600000u); break;
        case SP1_HCFG_POST_START_MS:    valid = (val <= 3600000u); break;
        case SP1_HCFG_RESTART_LIMIT:    valid = (val >= 1u && val <= 100u); break;
        case SP1_HCFG_RESTART_WINDOW_MS: valid = (val <= 3600000u); break;
        case SP1_HCFG_RESTART_I_PCT:    valid = (val >= 1u && val <= 200u); break;
        case SP1_HCFG_HV:               valid = (val <= 1u); break;
        default: break;
      }
      if (valid) mc_hunt_cfg_set((uint8_t)idx, val);
    }
    return;
  }
  /* HD — профиль к заводским и отложенное сохранение. */
  if (match(buf, len, "HD", 2) && len == 2)
  {
    if (!mc_cal_busy()) { mc_hunt_cfg_defaults(); mc_cfg_save_req = 1u; }
    return;
  }
  /* HV0/HV1 — автомат восстановления после раскачки (SP1). */
  if (match(buf, len, "HV", 2) && len >= 3) { if (mc_cal_busy()) return; mc_hunt_cfg_set(SP1_HCFG_HV, (buf[2] == '1') ? 1u : 0u); return; }
  /* ED0/ED1 — забывание оценки на выбеге: 0 — tau 2 с, 1 — 0.7 с. */
  if (match(buf, len, "ED", 2) && len >= 3) { mc_coast_fast = (buf[2] == (char)0x30) ? 0u : 1u; return; }
  /* ADxxx — задержка авторазблокировки после старта, мс (0 = только UL1) */
  if (match(buf, len, "AD", 2) && parse_u32(buf, len, 2, &v)) { if (mc_cal_busy()) return; if (v >= 0 && v <= 60000) arm_delay_ms = (uint32_t)v; return; }

  /* EWxxx — окно усреднения периода энкодера, мкс: 1000..60000.
     60000 — прежние ~60 мс (полный оборот на высоких оборотах),
     6000  — один-два периода, минимальная задержка измерения. */
  if (match(buf, len, "EW", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 1000 && v <= 60000) enc_win_us = (uint32_t)v; return; }
  if (match(buf, len, "TL", 2) && len >= 3) { if (!mc_cal_busy()) torque_limit = (buf[2] == '1'); return; }

  /* BTxxx — длительность форсажа при набросе нагрузки, мс (0=выкл, 100..5000) */
  if (match(buf, len, "BT", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v == 0 || (v >= 100 && v <= 5000)) boost_time_ms = (uint32_t)v; return; }

  /* SSxxx — «цифровой конденсатор»: скорость нарастания ШИМ */
  if (match(buf, len, "SS", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 1 && v <= 100) ss_step = (uint32_t)v; return; }

  /* RUxxx / RDxxx — скорость разгона и торможения уставки */
  if (match(buf, len, "RU", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 1 && v <= 100) ramp_step_up = (uint32_t)v; return; }

  if (match(buf, len, "RD", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 1 && v <= 100) ramp_step_down = (uint32_t)v; return; }

  /* UVxxx — напряжение сети для пересчёта напряжения на двигателе */
  if (match(buf, len, "UV", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 100 && v <= 300) line_voltage = (uint32_t)v; return; }

  /* RVxxx — виртуальный задатчик оборотов. Границы — рабочий диапазон
     RL..RH, а не потолок железа: задание вне него прошивка молча
     отвергнет, и человек не поймёт, почему обороты не поехали. */
  if (match(buf, len, "RV", 2) && parse_u32(buf, len, 2, &v))
  {
    if (mc_cal_busy()) return;
    if (v >= (int32_t)rpm_lo && v <= (int32_t)rpm_hi) { rpm_virt = (uint32_t)v; rpm_virt_sw = 1; }
    return;
  }

  /* RL — нижняя граница рабочего диапазона, RH — верхняя.
     Проверяем и по границам железа, и по взаимному порядку: RL не может
     оказаться выше RH, иначе задатчик даст отрицательный размах. */
  if (match(buf, len, "RL", 2) && parse_u32(buf, len, 2, &v))
  {
    if (mc_cal_busy()) return;
    if (v >= RPM_MIN && v <= (int32_t)rpm_hi - 100) { rpm_lo = (uint32_t)v; return; }
  }
  if (match(buf, len, "RH", 2) && parse_u32(buf, len, 2, &v))
  {
    if (mc_cal_busy()) return;
    if (v <= RPM_MAX && v >= (int32_t)rpm_lo + 100) { rpm_hi = (uint32_t)v; return; }
  }

  /* OL1 / OL0 — включить и выключить разомкнутый контур.
     При выходе ШИМ обнуляется: иначе остаточное задание подхватил бы
     обычный режим и мотор дёрнулся бы на пуске. */
  if (match(buf, len, "OL", 2) && len >= 3)
  {
    if (mc_cal_busy()) return;      /* режим зафиксирован на время сбора */
    if (buf[2] == '1') { ol_mode = 1; ol_duty = 0; ol_pot = 0; }
    else               { ol_mode = 0; ol_duty = 0; }
    return;
  }

  /* OPxxx — задание ШИМ напрямую, в промилле (0..900, 900 = 90 %).
     Действует только в разомкнутом режиме. */
  if (match(buf, len, "OP", 2) && parse_u32(buf, len, 2, &v))
  {
    if (mc_cal_busy()) return;
    if (v >= 0 && v <= PWM_MAX) { ol_duty = (uint32_t)v; ol_pot = 0; }
    return;
  }

  /* OT1 / OT0 — отдать задание ШИМ потенциометру или вернуть терминалу */
  if (match(buf, len, "OT", 2) && len >= 3) { if (mc_cal_busy()) return; ol_pot = (buf[2] == '1'); return; }

  /* ================== ТЯГОВЫЙ РЕЖИМ ==================
     TQ1/TQ0 — включить/выключить управление моментом.
     Взаимоисключающ с OL: там контуров нет вообще. */
  if (match(buf, len, "TQ", 2) && len >= 3)
  {
    if (mc_cal_busy()) return;      /* режим зафиксирован на время сбора */
    if (buf[2] == '1') { tq_mode = 1; ol_mode = 0; ol_duty = 0; }
    else                 tq_mode = 0;
    return;
  }

  /* SPn — источник скорости для контура: 0 энкодер, 1 модель, 2 авто.
     Позволяет проверить бездатчиковый режим, не вынимая разъём.
     Смена источника сбрасывает память контура: измеренные обороты меняются
     скачком, и без сброса ПИД отрабатывает его как настоящую ошибку. */
  if (match(buf, len, "SP", 2) && len >= 3)
  {
    if (mc_cal_busy()) return;      /* режим зафиксирован на время сбора */
    if (buf[2] >= '0' && buf[2] <= '2')
    {
      uint8_t ns = (uint8_t)(buf[2] - '0');
      if (ns != spd_src) { spd_src = ns; mc_speed_ref_reset(); }
    }
    return;
  }

  if (match(buf, len, "TC", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= RPM_MIN && v <= RPM_MAX) tq_rpm_cap = (uint32_t)v; return; }

  if (match(buf, len, "TB", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 0 && v <= 2000) tq_band = (uint32_t)v; return; }

  if (match(buf, len, "TZ", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 0 && v <= 500) tq_dz = (uint32_t)v; return; }

  if (match(buf, len, "TR", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 1 && v <= 200) tq_rate = (uint32_t)v; return; }

  if (match(buf, len, "TM", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 0 && v <= 3000) tq_imax = (uint32_t)v; return; }

  if (match(buf, len, "TF", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 0 && v <= 1000) tq_floor = (uint32_t)v; return; }

  if (match(buf, len, "TS", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 0 && v <= 600000) tq_hold_ms = (uint32_t)v; return; }

  /* CPxxx / CIxxx — контур ТОКА. */
  if (match(buf, len, "CP", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v > 0 && v <= 5000) ci_kp = v; return; }

  if (match(buf, len, "CI", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 0 && v <= 5000) ci_ki = v; return; }

  /* NC1/NC0 — нелинейный (быстрый) коэффициент контура тока.
     NTnn — порог ошибки в процентах от уставки (1..100),
     NMnn — множитель в десятых (10..50, то есть ×1.0..×5.0). */
  if (match(buf, len, "NC", 2) && len >= 3) { if (mc_cal_busy()) return; nc_en = (buf[2] == '1'); return; }
  if (match(buf, len, "NT", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 1 && v <= 100) nc_thr = (uint32_t)v; return; }
  if (match(buf, len, "NM", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 10 && v <= 50) nc_mul = (uint32_t)v; return; }

  /* CLxxxx — предел тока в отсчётах АЦП (834 = 1.00 А, шунт 0.082 Ом).
     НОВОЕ: без этой команды шунт и лимит менялись только перепрошивкой. */
  if (match(buf, len, "CL", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy() || mc_inverter_on) return; if (v >= 50 && v <= 3000) current_limit_set = (uint32_t)v; return; }

  /* DLxx — предел скважности ШИМ в процентах, 0..90 (0 = не ограничено).
     Это потолок, выше которого контур не поднимет ШИМ ни при каких
     оборотах. Защита от разноса: если энкодер откажет и обороты «пропадут»,
     регулятор упрётся в этот предел, и мотор не разгонится выше скорости,
     соответствующей этой скважности. Хранится во Flash вместе с настройками. */
  if (match(buf, len, "DL", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v <= 90) duty_lim_pct = (uint8_t)v; return; }

  /* CNxxx — пол току (отсчёты АЦП, 5..current_limit_set). Абсолютный минимум,
     до которого PA3 опускает порог. В отличие от CL — не процент, а отсчёты:
     иначе пол разъезжался при каждой смене предела. */
  if (match(buf, len, "CN", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 5 && v <= (int32_t)current_limit_set) cl_min_abs = (uint32_t)v; return; }

  /* ================= ТАБЛИЦА АДАПТИВНЫХ КОЭФФИЦИЕНТОВ =================
     ZD          — выдать таблицу на ПК
     ZR          — вернуть заводские значения
     Z<n>P<v>    — Kp зоны n (n = 0..5)
     Z<n>I<v>    — Ki зоны n
     Z<n>D<v>    — Kd зоны n
     Z<n>R<v>    — обороты узла n
     Пример: Z3P280 — в зоне 3 поставить Kp = 280 */
  if (match(buf, len, "ZD", 2)) { mc_zone_dump_req = 1; return; }
  /* EL — выдать журнал аварий: коды, время с запуска, обороты, ток, ШИМ */
  if (match(buf, len, "EL", 2)) { mc_trip_log_req = 1; return; }
  /* TD — выдать кольцевую трассу контура: 256 отсчётов с частотой контура
     (225 Гц, ~1.14 с). Уходит ТОЛЬКО в USB CDC строками "T,...": панель
     ESP разбирает поток JSON и на посторонних строках ловит битые кадры,
     поэтому в Wi-Fi мост трасса не попадает.
     TD1 — не снимать снимок сразу, а ждать события: триггер по расхождению
     задания и энкодера, затем 128 отсчётов пост-записи и автоматическая
     выгрузка. Так в файле есть и то, что было до события. */
  if (match(buf, len, "TD", 2))
  {
    if (len >= 3 && buf[2] == '1') mc_trace_arm();
    else                           mc_trace_dump_req = 1;
    return;
  }
  if (match(buf, len, "ZR", 2)) { if (!mc_cal_busy()) mc_zones_default(); return; }
  /* ZP — поднять рабочую точку 03.12.2026 (узел 2000 = 2014/400/48).
     Отдельно от ZR, чтобы «завод» и «рабочая точка» не путались. */
  if (match(buf, len, "ZP", 2)) { if (!mc_cal_busy()) mc_zones_work(); return; }

  /* --- Калибровка датчика напряжения AMC1311 --------------------------
     UZ        — запомнить ноль (мотор обесточен, на клеммах 0 В)
     US<мВ>    — пересчитать крутизну при известном напряжении, например
                 US60300 для 60.30 В по мультиметру
     Сохраняются в Cfg_t командой w. */
  if (match(buf, len, "UZ", 2)) { if (!mc_cal_busy() && !mc_inverter_on) mc_u_zero(); return; }
  if (match(buf, len, "US", 2) && parse_u32(buf, len, 2, &v))
  { if (!mc_cal_busy() && !mc_inverter_on) mc_u_span((int32_t)v); return; }

  /* UO0/UO1 — источник напряжения для модели.
     UO1 — расчёт duty·bus и заводская kФ, датчик только диагностика;
     UO0 — датчик, если он проходит доверие. После сброса — UO1. */
  if (match(buf, len, "UO", 2) && len >= 3)
  { if (mc_inverter_on) return;
    if (buf[2] == '0' || buf[2] == '1')
      mc_u_force_calc = (buf[2] == '1') ? 1u : 0u;
    return; }

  /* UK<промилле> — во сколько раз измеренные вольты переводятся в шкалу
     модели (kФ и R откалиброваны против расчётного U). 1480 = 1.48;
     0 — модель принудительно на расчёте, даже если датчик в доверии. */
  if (match(buf, len, "UK", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy() || mc_inverter_on) return; if (v >= 0 && v <= 3000) u_scale_pm = (uint32_t)v; return; }

  /* UH<дВ> — потолок по измеренному напряжению для защиты от разноса:
     скважность срезается, когда датчик видит U >= UH. 600 = 60.0 В,
     0 — потолок выключен. */
  if (match(buf, len, "UH", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy() || mc_inverter_on) return; if (v >= 0 && v <= 6000) u_hi_dv = v; return; }

  /* EU<мс>/EI<мс> — постоянные времени фильтров оценщика (напряжение и ток).
     Только RAM: в конфиг не пишутся, после сброса снова 355 мс. Диапазон
     5…2000 мс. Нужны для подбора сглаживания без перепрошивки: на переходных
     длинный фильтр даёт запаздывание I·R, короткий — шум на ШИМ. */
  if (match(buf, len, "EU", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 5 && v <= 2000) est_tau_u_ms = (uint16_t)v; return; }
  if (match(buf, len, "EI", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 5 && v <= 2000) est_tau_i_ms = (uint16_t)v; return; }

  if (buf[0] == 'Z' && len >= 4 && buf[1] >= '0' && buf[1] <= '9')
  {
    if (mc_cal_busy()) return;
    uint32_t n = (uint32_t)(buf[1] - '0');
    if (n >= ZONES_N) return;
    if (!parse_u32(buf, len, 3, &v)) return;

    switch (buf[2])
    {
case 'P': if (v >= 0 && v <= MC_PID_MAX) zone_kp[n] = v; break;
      case 'I': if (v >= 0 && v <= MC_PID_MAX) zone_ki[n] = v; break;
      case 'D': if (v >= 0 && v <= MC_PID_MAX) zone_kd[n] = v; break;
      case 'R':
        if (v >= 50 && v <= RPM_MAX * 2) { zone_rpm[n] = v; mc_zones_fix(); }
        break;
      default: break;
    }
    return;
  }

  /* FR<n> — сдвиг фильтра оборотов (1..4), FD<n> — сдвиг фильтра D (1..4),
     SL<n> — делитель контура скорости (1..32). Настройка на живом моторе. */
  if (match(buf, len, "FR", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 1 && v <= 4) rpm_filt_shift = (uint32_t)v; return; }

  if (match(buf, len, "FD", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 1 && v <= 4) derr_filt_shift = (uint32_t)v; return; }

  /* SL1..SL32: заводское значение speed_loop_div = 16, поэтому прежний
     потолок 8 не давал вернуть его обратно после первой же команды SL. */
  if (match(buf, len, "SL", 2) && parse_u32(buf, len, 2, &v))
  { if (mc_cal_busy()) return; if (v >= 1 && v <= 32) speed_loop_div = (uint32_t)v; return; }

  /* KPxxx / KIxxx / KDxxx — контур СКОРОСТИ */
  if (buf[0] == 'K' && len >= 3 && parse_u32(buf, len, 2, &v))
  {
    if (mc_cal_busy()) return;
    if (v < 0 || v > MC_PID_MAX) return;
    if      (buf[1] == 'P') kp_user = v;
    else if (buf[1] == 'I') ki_user = v;
    else if (buf[1] == 'D') kd_user = v;
    else return;
    /* Ручные коэффициенты имеют смысл только при выключенной автоподстройке,
       иначе их тут же перетирали зоны. */
    pid_auto = 0;
    return;
  }

  /* Pxxx — пауза после срабатывания токовой защиты */
  if (buf[0] == 'P' && parse_u32(buf, len, 1, &v))
  { if (mc_cal_busy()) return; if (v >= 100 && v <= 30000) pause_time_ms = (uint32_t)v; return; }

  /* ====================== ОДНОБУКВЕННЫЕ КОМАНДЫ ====================== */
  if (len == 1)
  {
    switch (buf[0])
    {
      case 'j': json_mode = 1; break;
      case 'o': json_mode = 0; break;
      case '0': if (!mc_cal_busy()) current_prot_mode = 0; break;   /* рабочий  */
      case '1': if (!mc_cal_busy()) current_prot_mode = 1; break;   /* отладка  */
      case '2': if (!mc_cal_busy()) current_prot_mode = 2; break;   /* тест     */
      case '3': if (!mc_cal_busy()) current_prot_mode = 3; break;   /* тяговый  */
      case 'a': if (!mc_cal_busy()) pid_auto = 1; break;
      case 'm': if (!mc_cal_busy()) pid_auto = 0; break;
      case 'r': if (!mc_cal_busy()) pid_ripple = 1; break;
      case 's': if (!mc_cal_busy()) pid_ripple = 0; break;
      case 'w': if (!mc_cal_busy()) mc_cfg_save_req = 1; break;     /* НЕ пишем Flash из ISR */
      default: break;
    }
  }
}