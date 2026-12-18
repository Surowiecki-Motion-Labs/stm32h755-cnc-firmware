# Hardware bring-up checklist — STM32H755 CNC v1.2 / v1.3

Cel: przejść od symulatora do pierwszej bezpiecznej pracy na płytce NUCLEO-H755ZI-Q
z firmware **v1.3.0 + safety/homing/spindle (#12/#13)** oraz HMI z reconnectem (#6).

> Symulator sprawdza logikę i protokół (E-stop, krańcówki, ALARM, homing, PWM, streaming),
> ale **nie** zastępuje pomiarów elektrycznych, testu drgań styków, czasu reakcji
> sprzętowego E-stop ani kalibracji 0–10 V.

## 1. Mapa pinów (CM4)

| Funkcja | Piny | Poziom aktywny / uwagi |
| --- | --- | --- |
| STEP/DIR X | PE8 / PE9 | jak dotychczas |
| STEP/DIR Y | PE10 / PE11 | jak dotychczas |
| STEP/DIR Z | PE12 / PE13 | jak dotychczas |
| ENA driverów | PE7 | aktywny nisko |
| X / Y / Z krańcówka-home | PE0 / PE1 / PE2 | aktywne nisko, pull-up (styki NO do GND) |
| E-stop | PE3 | aktywne nisko, pull-up — patrz §7 (fail-safe) |
| ALARM X/Y/Z (CL57Y) | PE4 / PE5 / PE6 | aktywne nisko (otwarty kolektor do GND) |
| Wrzeciono PWM 0–10 V | PA6 (TIM3_CH1) | 1 kHz (64 MHz / 64 / 1000), duty 0–100 % RPM max |
| Wrzeciono DIR | PE14 | wysoki = CW |
| Wrzeciono przekaźnik/ENA | PE15 | aktywny wysoko |

Sprawdź, że wybrane piny są wyprowadzone na złączach płytki i nie kolidują z innymi
peryferiami; w razie zmiany popraw `CM4/Core/Inc/main.h`, `config_cm4.h`,
`stm32h7xx_hal_msp.c` (AF dla PA6) i tablicę w `safety.c`.

## 2. Przed pierwszym włączeniem

- [ ] Zasilanie logiki 5 V/3.3 V zmierzone; wspólna masa sterownika, driverów i przekaźników.
- [ ] E-stop: przemyślany obwód fail-safe (przekaźnik bezpieczeństwa / NC), zgodny z `SAFETY_ESTOP_ACTIVE_STATE`.
- [ ] Krańcówki: styki NO do GND na PE0–PE2 (lub zmienione makra poziomości); sprawdź ciągłość.
- [ ] Wyjścia ALARM CL57Y podłączone do PE4–PE6 (sprawdź polaryzację wyjścia drivera).
- [ ] Przekaźnik wrzeciona na PE15, DIR na PE14, wejście 0–10 V konwertera z PA6; wspólna masa.
- [ ] Drivery odłączone od silników lub silniki uniesione na czas pierwszych testów.
- [ ] Wrzeciono odłączone od narzędzia / wrzeciono bez obciążenia na czas kalibracji.

## 3. Boot i komunikacja

- [ ] Zbuduj artefakty z tagu: `bash scripts/build_arm.sh all` (CM7 + CM4 `.elf/.hex/.bin`).
- [ ] Flash obu rdzeni; sprawdź sync HSEM (CM4 nie startuje przed CM7).
- [ ] `VER;` → `VER:1.3.x`; `RTSTATUS;` zawiera `QF/QL`, `SPWM/SENA`, `VER=`.
- [ ] Diody/port COM USB CDC pojawiają się w systemie; brak `ERR:OVF` przy spokojnym strumieniu.

## 4. Wejścia safety (bez ruchu)

- [ ] Po resecie: `RTSTATUS` → `ALARM=0;ESTOP=0;FLT=0`.
- [ ] Krótki glitch (< 3 próbek) na E-stop/krańcówce jest filtrowany; stabilne zwarcie ≥ 3 próbki zadziała.
- [ ] Załącz E-stop → `ESTOP=1;FLT=1` (zatrzask), `BUSY=0`, ENA off; po zwolnieniu nadal `ESTOP=1`.
- [ ] `STOP;` po zwolnieniu E-stop → `ESTOP=0;FLT=0`, `STATUS:IDLE`.
- [ ] E-stop nadal wciśnięty + `STOP;` → `ESTOP=1;FLT=1` (nie kasuje aktywnego faultu).
- [ ] Każdy ALARM drivera (X/Y/Z) → `ALARM=1;FLT=2/4/8`; po zwolnieniu i `STOP;` → `ALARM=0;FLT=0`.
- [ ] Krańcówka podczas ruchu → `ALARM=1;FLT=16/32/64`; timeout homingu → `FLT=128`.
- [ ] Krańcówki X/Y/Z: ręczne naciśnięcie zmienia stan odczytu (test przez homing lub diagnostykę).

## 5. Wrzeciono (bez narzędzia)

- [ ] `GC:M3 S10000;` przy `SPINDLE_RPM_MAX=20000`: `RTSTATUS` → `SPON=1;SERPM=10000;SDIR=1;SPWM=500;SENA=1;`.
- [ ] Pomiar na PA6: ~1 kHz, ~50 % duty; na konwerterze ~5.0 V (skalibruj 0–10 V dla 0–20000 RPM).
- [ ] `SOVR:50;` → `SPWM=250` (2.5 V), `SERPM=5000`; `SOVR:150;` → 15 V? (max 10 V przy 100 %? sprawdź clamp RPM max).
- [ ] `GC:M4 S8000;` → `SDIR=0`, DIR niski, PWM wg RPM/override.
- [ ] `GC:M5;` → `SPWM=0;SENA=0`, przekaźnik off, 0 V.
- [ ] E-stop w trakcie pracy wrzeciona → natychmiast `SPON=0;SPWM=0;SENA=0`; `GC:M3 ...` odrzucone do recovery.
- [ ] Sprawdź, że PWM 1 kHz nie wpływa na STEP/DIR (TIM1/TIM2).

## 6. Ruch, homing i limity

- [ ] Pierwszy ruch ostrzega 500 ms settle + 2 ms DIR; sprawdź kierunki X/Y/Z na małym jogu.
- [ ] Szerokość impulsu STEP ~10 µs (przy F6000 może być ograniczona okresem ~8 µs).
- [ ] Homing X (G28) — dwubiegowy: szybki seek (10 mm/s) do krańcówki → back-off 0,25 mm → wolny re-seek (1,25 mm/s) → finalny back-off 0,05 mm; `HOMED=1`, pozycja = offset.
- [ ] Porównaj czasy/ARR faz: szybki seek ~12800 steps/s, wolny ~1600 steps/s, back-off ~6400 steps/s.
- [ ] Homing Y/Z oraz `homing_start_selected` (jeśli używane) — sekwencyjnie, `BUSY=1` widoczne w RTSTATUS.
- [ ] Brak krańcówki → po `HOMING_MAX_TRAVEL_STEPS` (100 mm) `ALARM=1;FLT=128`, `HOMED=0`; recovery przez `STOP;`.
- [ ] G28 w programie (`ADD:G28; ADD:G1 ...; RUN;`) czeka na zakończenie ruchu i wykonuje homing.
- [ ] Ruch w stronę aktywnej krańcówki (normalny G1) → odrzucony/stop + `ALARM=1`, ENA off; ruch w drugą stronę dozwolony.
- [ ] E-stop w trakcie ruchu → STEP zatrzymany, ENA off, kolejka wyczyszczona, `STATUS:ERROR`; po zwolnieniu `STOP;` i ponowny ruch działa.
- [ ] ALARM drivera w trakcie ruchu → jak wyżej.
- [ ] E-stop w trakcie homingu → `BUSY=0`, ENA off, osie nie `HOMED`.

## 7. Uwagi bezpieczeństwa i znane ograniczenia

- **E-stop fail-safe:** domyślne `SAFETY_ESTOP_ACTIVE_STATE = GPIO_PIN_RESET` oznacza aktywny poziom niski
  (zwarcie do GND). Dla styków NC (bezpiecznych przy zerwaniu przewodu) użyj przekaźnika
  bezpieczeństwa z wyjściem zwierającym do GND przy zadziałaniu **albo** zmień
  `SAFETY_ESTOP_ACTIVE_STATE` na `GPIO_PIN_SET` i podłącz styk NC PE3–GND (normalnie niski, zadziałanie/zerwanie → wysoki).
- **Debounce:** programowy filtr 3 kolejnych próbek (`SAFETY_DEBOUNCE_SAMPLES`);
  na płytce nadal zalecany RC/filtr sprzętowy na przewodach krańcówek i E-stop.
- **Krańcówka jako limit tylko w kierunku ujemnym:** pojedyncza krańcówka na oś pełni rolę
  home/min; ruch dodatni nie jest limitowany (brak krańcówek max).
- **Clock TIM3:** założono 64 MHz timer kernel (PSC=63 → 1 MHz, ARR=999 → 1 kHz). Zmierz
  częstotliwość na PA6 i skoryguj `SPINDLE_PWM_PRESCALER`/`SPINDLE_PWM_PERIOD_TICKS` przy
  innej konfiguracji RCC.
- **Kalibracja 0–10 V:** mapowanie liniowe 0–`SPINDLE_RPM_MAX`; sprawdź minimum VFD i dobierz
  ewentualnie offset/min RPM.
- **HMI reconnect:** na Windows sprawdź fizyczne odłączenie USB CDC (zniknięcie COM,
  ponowne pojawienie, automatyczny retry, resync `STATUS/RTSTATUS`, brak auto-RUN).
- **Wydajność USB:** przy streamingu 100+ linii/s sprawdź log HMI pod kątem `ERR:*`,
  kolejkę TX i ewentualne przeciążenie logu UI.
- **Symulator nie obejmuje:** NVIC/HAL/silicon timing, USB enumeration/endpoints, drgań
  styków, noisa, rzeczywistych czasów reakcji E-stop i kalibracji analogowej.

## 8. Podpis bring-up

- [ ] Testy z §3–§6 zaliczone
- [ ] Data / osoba / wersja firmware: ______________________
- [ ] Uwagi / odstępstwa: __________________________________
