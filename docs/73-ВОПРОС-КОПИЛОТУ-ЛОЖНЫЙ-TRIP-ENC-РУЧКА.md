# Вопрос Copilot: ложный TRIP_ENC (reason=1) после останова ручкой в ноль и возврата ручки

Дата: 18.12.2026. Продолжение `docs/68`, `docs/69`, `docs/72`.
Лог: [`logs/telemetry-2026-12-18-04-59-29.csv`](../logs/telemetry-2026-12-18-04-59-29.csv)
(360 строк, 55,5 с, `mfw = 30c84c5-enc9`, 97 колонок, `sl=2`).
Разбор: [`docs/72`](72-ENC9-ЛОЖНЫЙ-TRIP-ENC-ПОСЛЕ-ОСТАНОВА-РУЧКОЙ-04-59-29.md).
Правка **в код ещё не внесена** (enc9 на стенде, вопрос на ревью).

## Что произошло (факт)

Сценарий владельца: пуск кнопкой (мотор раскрутился) → **реальная ручка
оборотов** опущена до минимума (до нуля — мотор останавливается, это
штатный «стоп ручкой») → ручка поднята обратно «чтобы опять включить» →
через ≤0,1 с высвечивается авария «энкодер». Так **три раза подряд**.

В логе 3 срабатывания `TRIP_ENC`, `ereason=1` (строки i=105, 258, 328):

| # | t, с | Ручка ушла < 50 с | Последний фронт энкодера, с | Возраст фронта на TRIP, с | iref заморожен, А | pot при TRIP | rpm_set при TRIP | rn |
|---|---|---|---|---|---|---|---|---|
| 1 | 16,0 | ~13,8 | 14,37 | 1,54–1,65 | 0,153 | 122 | 211 | 22→23 |
| 2 | 39,2 | 37,65 | 37,92 | 1,21–1,36 | 0,000 | 146 | 242 | 24→25 |
| 3 | 49,9 | 48,62 | 48,72 | 1,08–1,24 | 0,513 | 179 | 285 | 26→27 |

- Во всех трёх на TRIP: `rpm=0`, `renc=0`, `eg=0` (глитчей нет), `eok` стоит,
  `ht=0`, `tfo=0`, `ol=0`, `tq=0`, `on` 1→0, `rs=3`, `rn+1`
  (`control_reset(3)` в ветке `!mc_inverter_on`).
- Пока ручка стоит в нуле (1–1,5 с) — **аварии нет**, хотя `enc_moved=1`
  с прошлого хода и `age` уже > 500 мс.
- В момент TRIP `iref`/`duty` в строке уже 0 (сброс), а до TRIP в стоянке
  `mc_i_ref` был **заморожен**: 0,153 / 0,000 / 0,513 А — ниже
  `current_limit/4 = 2003/4 ≈ 501` отсч = 0,60 А (в логе `limit=2003`,
  `cl_a=2.40` — команда `CL2003`), `duty=0` → `driving=0`.
- После сброса защёлки кнопкой (i=199, 30,1 с и i=286, 43,5 с: `on=1,
  trip=0, rs=1, rn+1`) пуски нормальные: разгон до 699 и 697 об/мин.
  Перед каждым — снова плавный сброс ручки (300→4→0 об/мин) и возврат.
- В строке TRIP `eage` = 161 000 / 187 623 / 175 414 мкс — это **уже после**
  `control_reset(3)`, т.е. после TRIP; реальный возраст до срабатывания
  считается по строкам перед TRIP (колонка `eage` доходит до 1 543 930,
  1 208 191, 1 082 317 мкс).

## Текущий код (enc9)

`Core/Inc/mc.h`:

```c
#define PWM_MAX             900
#define RPM_MIN             30
#define I_CNT_PER_A         834
#define CURRENT_LIMIT       1668      /* заводской CL; в логе пришло CL2003 (2.40 А) */
#define START_LIMIT_TIME_MS 2000u
#define START_PWM_MAX_PCT   30u       /* потолок ШИМ на старте, % от PWM_MAX */
#define START_PWM_TIME_MS   800u
#define ENC_FAULT_MS        500u      /* мин. порог возраста фронта (обрыв) */
#define ENC_FAST_FAULT_MS   300u      /* быстрый TRIP_ENC при насыщении контура */
#define ENC_PERIOD_FACTOR_X10 25u     /* порог = 2.5 × последний принятый период */
#define ENC_PERIOD_MAX_MS   5000u
#define ENC_TIMEOUT_US      300000u
#define ENC_MOVE_RPM        30u
#define ENC_STALL_RPM       10u
#define ENC_START_CONFIRM_MS 1500u    /* пуск не подтверждён: нет хода за это время */
```

`Core/Src/mc.c`, `mc_task()`, ветка `pot_stop` (строки 2846–2866):

```c
    /* Потенциометр оборотов в нуле — стоп или стоп по ручке тока в тяге.
       В обычном режиме при активном виртуальном задатчике (ползунок RV)
       физический PA2 может стоять в нуле — это НЕ команда стоп. ... */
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
```

Порядок в `mc_task()`: `speed_and_limits()` вызывается **раньше** (строки
2750–2754, каждый `SL=2`-й блок, 225 Гц), чем блок `pot_stop` (2852).

`speed_and_limits()`, защита `TRIP_ENC` (строки 2009–2054):

```c
  {
    int32_t  rpe    = (mc_rpm_enc < 0) ? -mc_rpm_enc : mc_rpm_enc;
    uint32_t age_ms = (mc_us() - enc_last_us) / 1000u;
    uint8_t  driving = (mc_duty > (uint32_t)(PWM_MAX / 10)) ||
                       (mc_i_ref > (int32_t)(current_limit / 4));

    uint32_t last_period_ms = enc_last_d / 1000u;
    if (last_period_ms < 1u) last_period_ms = 1u;
    if (last_period_ms > ENC_PERIOD_MAX_MS) last_period_ms = ENC_PERIOD_MAX_MS;
    uint32_t dynamic_fault_ms = (last_period_ms * ENC_PERIOD_FACTOR_X10) / 10u;
    if (dynamic_fault_ms < ENC_FAULT_MS) dynamic_fault_ms = ENC_FAULT_MS;

    uint32_t duty_cap = (duty_lim_pct > 0u)
                      ? ((uint32_t)PWM_MAX * (uint32_t)duty_lim_pct) / 100u
                      : (uint32_t)PWM_MAX;
    uint8_t loop_saturated =
        (mc_i_ref >= (int32_t)(current_limit * 85u / 100u)) ||
        (mc_duty >= duty_cap * 90u / 100u);

    if (rpe >= ENC_MOVE_RPM) enc_moved = 1u;   /* ход был — обрыв отличим */

    uint8_t enc_lost =
        !ol_mode && !tq_mode && mc_inverter_on && driving &&
        enc_moved && rpe < ENC_STALL_RPM;

    if (enc_lost &&
        (age_ms > dynamic_fault_ms ||
         (loop_saturated && age_ms > ENC_FAST_FAULT_MS)))
    {
      enc_reason = 1u;
      trip_set(TRIP_ENC);
    }

    if (!ol_mode && !tq_mode && mc_inverter_on && driving &&
        !enc_moved && rpe < ENC_MOVE_RPM &&
        age_ms > ENC_START_CONFIRM_MS &&
        (now - on_tick) >= ENC_START_CONFIRM_MS)
    {
      enc_reason = 3u;
      trip_set(TRIP_ENC);
    }
  }
```

`control_reset()` (1453–1491): `rst_src=src; rst_cnt++;` обнуляет
`sp_integral_fx, sp_err_prev_fx, sp_err_filt_fx, ci_integral_fx`,
`enc_moved=0`, при `src!=3` `enc_reason=0`, затем `enc_reset_state()`
(`enc_last_us=now, enc_last_d=0`, кольцо/медиана/антиглитч), `soft_start=0`,
`oc_frames=0`, `rpm_ramp=100`, `mc_duty=0`, `mc_i_ref=0`, `i_ref_slew=0`,
`duty_tract_sat=0`, `sp_want=sp_want_pid=sp_ff=i_ff_slow=0`,
`kp_mul=kd_mul=1000`, `ripple_hold=0`, `tq_*`, `pwm_apply(0)`.
**`on_tick`, `start_tick`, `thermal_integral` не трогает** — их ставит
вызывающий.

Для сравнения, `button_task()`:

```c
  if (req && !mc_inverter_on && start_edge && !hw_stop_pending)
  {
    control_reset(1);
    thermal_integral = 0;
    on_tick = now;
    start_tick = now;
    if (mc_trip == TRIP_OC || mc_trip == TRIP_ENC ||
        mc_trip == TRIP_TQ_HOLD) mc_trip = TRIP_NONE;
    ...
  }
  if (!next && mc_inverter_on)
  {
    control_reset(2);
  }
```

`on_tick` используется в `START_LIMIT_TIME_MS` (1950) и `reason=3` (2049);
`start_tick` — в пусковом потолке ШИМ (3079–3085:
`(mc_rpm_meas < 500 && (now - start_tick) < START_PWM_TIME_MS) ||
(!enc_moved && (now - start_tick) < ENC_START_CONFIRM_MS)` → 30 % от PWM_MAX).

## Диагноз (подтверждён по коду и логу)

Ветка `pot_stop` останавливает мотор, но **не переводит привод в состояние
«остановлен/новый пуск»**: `mc_inverter_on` остаётся 1, `control_reset` не
вызывается. Следствия:
- `enc_moved` остаётся 1 с прошлого хода (обнуляется только в `control_reset`
  и `mc_trip_reset` для TRIP_ENC/TRIP_HW);
- `enc_last_us` — от последнего фронта перед остановом, `age_ms` растёт
  1,1–1,6 с;
- `on_tick`, `start_tick` — от давнего пуска;
- `mc_i_ref` заморожен на значении в момент останова (обновляется в основном
  пути `mc_task`, который пропускается `continue`).

Пока ручка в нуле: `duty=0`, `mc_i_ref` заморожен ниже `current_limit/4`
(0,60 А) → `driving=0` → защита молчит. Как только ручка поднимается выше 50:
ветка `pot_stop` перестаёт срабатывать → `speed_and_limits` (225 Гц) видит
ошибку оборотов и поднимает `mc_i_ref` выше 0,60 А (или `duty > 90‰`) →
`driving=1`; при этом `enc_moved=1`, `rpe=0<10`, `age_ms≈1,1–1,6 с >
dynamic_fault_ms (мин. 500 мс)` → `enc_reason=1`, `trip_set(TRIP_ENC)`.
`reason=3` сработать не может — он только для `!enc_moved`. Фактически новый
пуск ручкой принимается за «обрыв на ходу».

**Дополнительный риск:** в этом логе `mc_i_ref` в момент останова трижды
оказался ниже 0,60 А (0,153 / 0,000 / 0,513), поэтому пока ручка в нуле
`driving=0`. Если ручку сбросить в ноль рывком с нагрузки (например, `iref`
был ~0,8 А на 700 об/мин), замороженный `mc_i_ref` останется > 0,60 А →
`driving=1` уже в стоянке при ручке в нуле → `TRIP_ENC` reason=1 через
~0,5 с после остановки вала.

## Предлагаемая правка (черновик, на ревью)

Сделать `pot_stop` полноценным «стоп → пуск», как кнопка:

```c
static uint8_t pot_stopped = 0u;   /* рядом с pot_zero_tick, ~стр. 736 */
...
    if (pot_is_stop && pot_stop < 50u)
    {
      if (pot_zero_tick == 0) pot_zero_tick = HAL_GetTick();
      if ((HAL_GetTick() - pot_zero_tick) > 150u)
      {
        if (!pot_stopped)
        {
          pot_stopped = 1u;
          control_reset(2);     /* останов ручкой = полный сброс привода */
        }
        mc_duty = 0; pwm_apply(0);
        sp_integral_fx = 0; ci_integral_fx = 0;
        sp_kick_reset = 1u;
        duty_tract_sat = 0u;
        continue;
      }
    }
    else
    {
      pot_zero_tick = 0;
      if (pot_stopped)
      {
        pot_stopped = 0u;
        control_reset(1);       /* возврат ручки — новый пуск */
        uint32_t now = HAL_GetTick();
        on_tick = now;
        start_tick = now;
      }
    }
```

`thermal_integral` при пуске ручкой (в отличие от кнопки) предлагается
**не** обнулять, чтобы остановы ручкой не стирали тепловую память.

## ВОПРОС Copilot

> Подтверди диагноз и отревьюй предложенную правку. Нужен итоговый вариант
> (`unified diff` / `git apply`, файл/функция/строка, приоритет P0/P1).
> Не предлагай возвращать SP1/SP2, модель, датчик напряжения и менять
> пороги защиты без необходимости.
>
> 1. **Главное.** Достаточно ли `control_reset(2)` в момент срабатывания
>    `pot_stop` + `control_reset(1); on_tick=start_tick=now` при выходе из
>    `pot_stop`, или лучше/проще другой набор сбросов (например, только
>    `enc_moved=0; enc_reset_state(); mc_i_ref=0; sp_want=0; i_ref_slew=0;
>    soft_start=0; on_tick=start_tick=now`)? Не сломает ли `control_reset(1)`
>    привычный «подхват» при возврате ручки (ramp=100, soft_start=0 — как
>    при пуске кнопкой)? Нужно ли сохранять `sp_kick_reset=1` в ветке
>    `else` перед `control_reset(1)`?
> 2. **Флаг `pot_stopped`.** Где его сбрасывать, кроме ветки `else`:
>    при `!mc_inverter_on` (выключение тумблера/кнопкой, стр. 2758–2766),
>    при `mc_trip != TRIP_NONE`, при `ol_mode`, в `tq_mode`/`rpm_virt_sw`
>    (переключение на виртуальный задатчик), при `control_reset`?
>    Не будет ли пропущенного `control_reset(2)` или повторного
>    `control_reset(1)` (например: ручка в нуле → пуск кнопкой при той же
>    ручке в нуле → выход из pot_stop)? Нужен ли гистерезис порога 50/60
>    или выдержка против дребезга ручки около нуля?
> 3. **Гонка в том же блоке.** `speed_and_limits()` (стр. 2750) идёт до
>    блока `pot_stop`; в блоке, где ручка вернулась, `driving` ещё 0
>    (после `control_reset(2)` `mc_i_ref=0`, `mc_duty=0`), так ли это?
>    Не может ли `reason=1` успеть сработать на первом же тике до наших
>    сбросов? И не станет ли `reason=3` ложным при старте ручкой, если
>    мотор медленный (в логе 04-32-14 первые фронты 0,71–1,03 с, порог
>    1500 мс)?
> 4. **Замороженный `mc_i_ref`.** Подтверди, что дополнительный риск
>    (ручка в ноль рывком при `iref > current_limit/4` → причина 1 при
>    ручке в нуле через ~0,5 с) закрывается `control_reset(2)` в ветке
>    `pot_stop`. Если у тебя есть более простой/надёжный вариант — дай его.
> 5. **`thermal_integral`.** Правильно ли не обнулять его при пуске
>    ручкой? Или для единообразия с кнопкой обнулять?
> 6. **`start_tick` и пусковой потолок ШИМ.** После нашей правки
>    `start_tick=now` вновь включает 30 %-й потолок на `START_PWM_TIME_MS`
>    (800 мс, пока `rpm < 500` и пока `!enc_moved` до 1500 мс) — нормально
>    для пуска с места? Ничего не ломает на рабочем диапазоне (насос/
>    намотка, 700–1000 об/мин)?
> 7. **Телеметрия/диагностика.** Достаточно ли для проверки `rn`/`rs`
>    (ожидаем: +1 на `control_reset(2)` при останове ручкой, +1 на
>    `control_reset(1)` при возврате, `trip=0`, `ereason=0`) и `eage`?
>    Нужно ли отдельное поле/счётчик, или не трогать формат кадра (он
>    почти в лимите `TELEM_FRAME_MAX`)?
> 8. **План проверки на стенде.** Сценарии и ожидания: (а) пуск кнопкой →
>    ручка в ноль → пауза 0,5/2/5 с → ручка вверх (ждём `trip=0`, разгон);
>    (б) ручка в ноль рывком с ~700 об/мин (высокий `iref`) → пауза →
>    вверх (ждём `trip=0`); (в) ручка вниз ниже 50 на <150 мс и обратно
>    (стопа нет); (г) дребезг около 50; (д) останов тумблером/кнопкой как
>    раньше; (е) повторение опыта с обрывом провода энкодера на ходу
>    (защита должна по-прежнему срабатывать reason=1 за ~0,3–0,5 с).
>    Что ещё стоит проверить? Ожидаемая оценка риска правки (P0/P1) и
>    объём RAM (+1 байт `pot_stopped`).
