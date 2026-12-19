// ===================================================================
//  robot_uno_usb_ver_10.ino — программа для Arduino Uno («спинной мозг» робота)
//  Комплекс версии 13 (2026-11-19). Программы Pi: robot_main_ver_13.py, Test_5.py,
//  диагностика колёс pid_diag_ver_13.py. Программы комплекса 12 с ver_8 тоже работают (без АКБ).
//
//  ver_10 (2026-11-30): АЦП ADS1115 НА ШИНЕ УНЫ (проверка «включить и видеть значения»).
//   • ADS1115 (I2C 0x48, шина A4/A5 вместе с PCA9685 0x40 и MPU-6050 0x68) — внешний 16-битный
//     АЦП, подключённый каскадно через разъём платы PCA9685 (шина общая, адреса не конфликтуют).
//     Режим непрерывного преобразования, 128 SPS; опрос — в такт телеметрии, 20 Гц.
//   • Новый кадр 0x5F (7 байт): сыро́е значение int16 (старшим байтом вперёд), флаги (бит 0 —
//     АЦП отвечает), MUX (0..7), усиление (0..5), CRC8. Вольты и масштабы считает Pi
//     (таблица ADS_GAIN_FS в robot_common_ver_13.py).
//   • Параметры 17 и 18: вход АЦП (MUX: 0..3 — дифференциальные пары, 4..7 — AIN0..AIN3 − GND;
//     по умолчанию 4 = AIN0−GND) и усиление (0..5 → FSR ±6.144…±0.256 В; по умолчанию 1 = ±4.096 В,
//     1 LSB = 125 мкВ). После записи применяются сразу, в EEPROM НЕ пишутся, после перезагрузки —
//     4 и 1. Адрес ADS1115 задан выводом ADDR: GND → 0x48.
//   • Если АЦП нет/отвалился — Уна пробует его снова каждые 2 с (как MPU-6050), кадр 0x5F всё
//     равно шлётся (флаг 0), чтобы Pi отличал «прошивка ver_10 без АЦП» от старой прошивки.
//   • Протокол 0xA5/0xA6 и кадры 0x5B–0x5E не менялись. Старые программы Pi кадр 0x5F
//     просто пропускают (разбор по старт-байту). Телеметрия: 48+7 байт × 20 Гц ≈ 1.1 кБ/с.
//   • FW_VERSION в кадре 0x5D: 8 → 10 (по кадру 0x5F прошивку видно и без него).
//
//  ver_9 (2026-11-28): ИСХОДНАЯ ПОЗА РУКИ — ТРАНСПОРТНАЯ.
//   • SERVO_HOME: {ROT_STOP, 90, 90, 90} → {ROT_STOP, 13, 13, 120}. При каждом включении или
//     перезагрузке Uno (в том числе при открытии USB-порта программами Pi) рука складывается
//     в позу для перевозки: CH4 = 13°, CH8 = 13°, захват CH6 = 120° (раскрыт). Углы сняты
//     оператором в режиме обучения Test_Manip (--teach) 2026-11-28 и проверены на роботе:
//     в 13/13 серво не упираются в механические упоры.
//   • Следствие для программ Pi: Test_Manip (motion.py HOME) переведён на (13, 13, 120) — все
//     сценарии Test_Manip начинаются и заканчиваются в транспортной позе. При простое рука
//     сложена, а не поднята вверх. Протокол 0xA5/0x5A-0x5E, телеметрия и регулятор колёс
//     не менялись — совместимо с программами для ver_8.
//  ver_8 (2026-11-19): ЗАМЕР НАПРЯЖЕНИЯ АКБ И ПОРОГ ОСТАНОВКИ ПО РЕЖИМУ.
//   • Канал B энкодера ПЕРЕДНЕГО ЛЕВОГО колеса перенесён с A0 на D11 (ПЕРЕПАЯТЬ ОДИН ПРОВОД).
//     Освободившийся A0 — напряжение АКБ через делитель 100 кОм / 8,2 кОм (до 1,1 В), опорное
//     напряжение — внутреннее 1,1 В (не зависит от того, сколько даёт USB Pi).
//   • Новый кадр 0x5E (6 байт, 20 Гц): АЦП АКБ ×16 (среднее), порог остановки центр / бок (см), CRC8.
//     Вольты и заряд считает Pi (коэффициент делителя — в calib/data/battery.json).
//   • Параметры 15 и 16: порог остановки по центральному и боковым сонарам, см (Pi ставит 15 см в
//     «Поиске/Возврате» и 5 см в «Сборе»). Не пишутся в EEPROM, после перезагрузки — 15 / 10 см.
//   • Логика регулятора колёс — как в ver_7.
//
//  Правка 14.11.2026 (номер не менялся): в Arduino IDE скетч не компилировался («'Side' was not
//   declared»): IDE вставляет прототипы функций перед первой функцией файла, а функции настроек
//   (cfgDefaults…) стояли раньше описания struct Side. Блок настроек перенесён ниже; при чтении
//   EEPROM добавлена проверка всех чисел на разумность. Логика регулятора не менялась.
//  ver_7 (2026-11-13): НОВЫЙ РЕГУЛЯТОР СКОРОСТИ КОЛЁС.
//   Почему: с регулятором ver_6 робот не ехал, без него (клавиша P) ручной режим работал.
//   В ver_6 было три слабых места:
//    1) защита ВЫКЛЮЧАЛА борт: энкодер «не туда» дольше 0,25 с или колесо «стоит» при ШИМ > 45 %
//       дольше 0,8 с → ШИМ 0 до остановки. Любой плохой контакт, неверный знак энкодера,
//       перепутанные между бортами энкодеры или тугий старт моторов = робот стоит;
//    2) знаки энкодеров и мёртвая зона моторов были вписаны «по догадке» и менялись только перепрошивкой;
//    3) D-составляющая на шумной скорости (скорость по 1 шагу 20 мс = 9 импульсов) дёргала ШИМ.
//   Что сделано:
//    • Регулятор «упреждение + ПИ(Д) с защитой от накопления интеграла»:
//         ШИМ = упреждение(цель) + Kp·ошибка + Ki·∫ошибка − Kd·d(скорость)/dt
//      Упреждение = старт_борта + цель / наклон_борта — та же зависимость «ШИМ → скорость», что
//      работает в ручном режиме, но измеренная на роботе (pid_diag_ver_12.py calib) отдельно для
//      каждого борта. ПИ только поправляет остаток (нагрузка, разряд АКБ, разница бортов).
//      Интеграл не копится, когда ШИМ упёрся в 100 %, и ограничен ±40 % ШИМ.
//      Kd оставлен (ПИД), но по умолчанию 0: для скорости мотора он не нужен и усиливает шум.
//    • Скорость борта — по окну 100 мс (5 шагов), а не по одному шагу 20 мс: в 5 раз меньше шум.
//    • Защита НЕ выключает борт. Если энкодеры борта не подтверждают движение (колесо «стоит»
//      при заметном ШИМ дольше FB_MS = 700 мс, или крутится не в ту сторону дольше 0,3 с),
//      борт переходит на «езду без обратной связи»: ШИМ = упреждение, как в ручном режиме.
//      Робот едет, а Pi видит причину (байт 21 телеметрии, бит ST_STALL). Когда энкодеры снова
//      подтверждают движение (0,4 с), регулятор включается сам.
//    • Знаки всех 4 энкодеров, «энкодеры бортов перепутаны», старт и наклон каждого борта, MAX_TPS
//      и коэффициенты хранятся в EEPROM. Их пишет pid_diag_ver_12.py по замеру на роботе,
//      перепрошивать для этого не нужно. Без записи в EEPROM — значения по умолчанию ниже.
//    • Новые номера параметров 9..14 и кадр настроек 0x5D (по запросу параметром 0).
//   Программы Pi версии 11 работают с ver_7, но шлют свои kf 0.8 и max_tps 1800 (до перезагрузки
//   Uno), поэтому лучше версия 12. Параметр 6 (DEADBAND) в ver_7 не используется.
//  ver_6 (2026-11-13): все 4 энкодера, кадр колёс 0x5C. ЗП A перенесён с неисправного D12 на D10.
//  ver_5: ПИД скорости бортов. ver_4: три сонара. ver_3: исправлены направления колёс.
//
//  РАСПИНОВКА (ver_10: как в ver_9; на шине A4/A5 добавился ADS1115):
//   D0/D1   — USB (связь с Pi), ничем не занимать
//   D2 / D11— энкодер ПЕРЕДНЕГО ЛЕВОГО колеса: A (INT0) / B   (ver_8: B перенесён с A0 на D11)
//   D3 / A1 — энкодер ПЕРЕДНЕГО ПРАВОГО колеса: A (INT1) / B
//   A2 / A3 — энкодер ЗАДНЕГО ЛЕВОГО колеса: A (PCINT10) / B
//   D10/ D13— энкодер ЗАДНЕГО ПРАВОГО колеса: A (PCINT2) / B   (D12 на этом роботе неисправен)
//   D4..D7  — Motor Shield iArduino L298P (H2, E2, E1, H1) через перемычки
//   D8/D9   — сонар ЦЕНТР: Trig / Echo (место оставлено, пока не подключён)
//   A0      — ver_8: напряжение АКБ через делитель 100 кОм (к +АКБ) / 8,2 кОм (к GND)
//   A4/A5   — I2C: PCA9685 (0x40), MPU-6050 (0x68) и ver_10: ADS1115 (0x48, ADDR на GND)
//  Левый борт — клеммник M1, правый — M2.
//
//  КОМАНДА от Pi (9 байт, как в ver_5/ver_6):
//      0xA5, vL, vR, θ1, θ2, θ3, θ4, флаги, CRC8;  флаги: бит 0 = 1 — регулятор выключен (% = ШИМ)
//      С регулятором vL/vR — % скорости от MAX_TPS.
//  ПАРАМЕТР от Pi (5 байт): 0xA6, номер, значение (int16, старший байт первым), CRC8
//      1 KP×100   2 KI×100   3 KD×100   4 KF×100 (множитель упреждения, 100 = как замерено)
//      5 MAX_TPS (имп/с при 100 %)   6 — не используется (был DEADBAND)   7 ACCEL (%/с)
//      8 FB_MS (мс до езды без обратной связи; 0 — проверка выключена)
//      9 START_L×10, 10 START_R×10 — % ШИМ, с которого борт трогается (упреждение)
//      11 SLOPE_L×10, 12 SLOPE_R×10 — имп/с на 1 % ШИМ сверх старта
//      13 ENC_MASK: биты 0..3 — инвертировать энкодер ПЛ/ПП/ЗЛ/ЗП, бит 4 — энкодеры бортов перепутаны
//      14 ДЕЙСТВИЕ: 1 — записать текущие настройки в EEPROM, 2 — стереть EEPROM и взять значения
//         по умолчанию, 3 — перечитать EEPROM
//      15 ver_8: порог остановки центрального сонара, см   16 — боковых, см (не в EEPROM)
//      17 ver_10: вход ADS1115 (MUX): 0..3 — дифф. AIN0−AIN1 / AIN0−AIN3 / AIN1−AIN3 / AIN2−AIN3,
//         4..7 — AIN0..AIN3 относительно GND (не в EEPROM, по умолчанию 4)
//      18 ver_10: усиление ADS1115: 0..5 → FSR ±6.144 / ±4.096 / ±2.048 / ±1.024 / ±0.512 / ±0.256 В
//         (не в EEPROM, по умолчанию 1 = ±4.096 В, 1 LSB = 125 мкВ)
//      0  ЗАПРОС: Uno пришлёт кадр настроек 0x5D
//  ТЕЛЕМЕТРИЯ (20 Гц, числа старшим байтом вперёд; ver_8 — ещё кадр 0x5E, ver_10 — ещё 0x5F):
//   0x5B, 23 байта — как в ver_5/ver_6:
//      dC(2), dL(2), dR(2), gz(2), encL(2), encR(2), spdL(2), spdR(2),
//      pwmL(1), pwmR(1), статус(1), режим(1), обр.связь(1), CRC8
//      режим: бит 0 — регулятор вкл, бит 1 — MPU есть, бит 2 — настройки из EEPROM,
//             биты 4..7 — номер последнего принятого параметра
//      обр.связь (ver_7, было «резерв» = 0): биты 0-1 — левый борт, биты 2-3 — правый:
//             0 — регулятор работает, 1 — едет без обратной связи: энкодеры молчат,
//             2 — без обратной связи: энкодер считает не в ту сторону; бит 7 = 1 — прошивка ver_7
//   0x5C, 19 байт — как в ver_6: cntFL..cntRR(2×4), tpsFL..tpsRR(2×4), исправность(1), CRC8
//   0x5D, 30 байт — ver_7, только по запросу: версия, KP, KI, KD, KF (×100), MAX_TPS, ACCEL, FB_MS,
//      START_L, START_R, SLOPE_L, SLOPE_R (×10), ENC_MASK, EEPROM(1 — есть) — по 2 байта, CRC8
//   0x5E, 6 байт — ver_8: АЦП АКБ ×16 (0xFFFF — не мерили), порог стопа центр(1), бок(1), CRC8
//   0x5F, 7 байт — ver_10: АЦП ADS1115: сырое значение int16 (0 — ещё нет данных), флаги(1)
//      (бит 0 — АЦП отвечает на шине), MUX(1), усиление(1), CRC8. Кадр шлётся всегда.
//
//  Нужны библиотеки: Adafruit PWM Servo Driver Library. EEPROM — встроенная.
// ===================================================================

#include <stddef.h>
#include <Wire.h>
#include <EEPROM.h>
#include <Adafruit_PWMServoDriver.h>

const uint8_t FW_VERSION = 10;

// ---------- Что установлено на роботе (поменять и перепрошить) ----------
const bool USE_SONARS = false;  // сонары установлены?
const bool REAR_B     = true;   // у задних энкодеров подключён канал B (A3, D13)?
const bool USE_VBAT   = true;   // ver_8: делитель напряжения АКБ подключён к A0?
const uint8_t VBAT_PIN = A0;

// ---------- Пины Motor Shield iArduino (L298P) ----------
const int DIR_L = 7;   // H1 — направление клеммника M1
const int PWM_L = 6;   // E1 — ШИМ клеммника M1
const int DIR_R = 4;   // H2 — направление клеммника M2
const int PWM_R = 5;   // E2 — ШИМ клеммника M2

// ---------- Раскладка бортов по клеммникам (как в ver_6; ручной режим с ними работает) ----------
const bool SWAP_SIDES = false;  // true: левый борт на M2, правый на M1
const bool INVERT_L   = false;  // true: левый борт крутится не в ту сторону
const bool INVERT_R   = true;   // true: правый борт крутится не в ту сторону

// ---------- Четыре энкодера ----------
// 0 — переднее левое (FL), 1 — переднее правое (FR), 2 — заднее левое (RL), 3 — заднее правое (RR).
const uint8_t NW = 4;
const uint8_t FL = 0, FR = 1, RL = 2, RR = 3;
const uint8_t RR_A_PIN = 10;                    // D12 неисправен → D10. Вернуть 12, если починят
const uint8_t RR_A_BIT = RR_A_PIN - 8;           // бит в порту B (D8 = PB0 … D13 = PB5)
const uint8_t ENC_A[NW] = {2, 3, A2, RR_A_PIN};
const uint8_t ENC_B[NW] = {11, A1, A3, 13};   // ver_8: ПЛ-B на D11 (A0 — АКБ)
// Знаки энкодеров ПО УМОЛЧАНИЮ (бит 0 ПЛ … бит 3 ПП; бит 4 — энкодеры бортов перепутаны).
// На роботе их определяет и записывает в EEPROM pid_diag_ver_12.py — перепрошивать не нужно.
const uint8_t ENC_MASK_DEFAULT = 0b01010;       // правые инвертированы (как ENC_INVERT в ver_6)
// 469 имп. на оборот колеса (2 фронта A × 11 × редуктор ≈ 21.3)

// ---------- Сервоприводы манипулятора на каналах PCA9685 ----------
const uint8_t SERVO_CH[4]   = {11, 4, 8, 6};
const uint8_t ROT_IDX  = 0;                      // серво 360° (поворот основания)
const uint8_t ROT_STOP = 115;                    // «стоп» серво 360°
const uint8_t SERVO_HOME[4] = {ROT_STOP, 13, 13, 120}; // ver_9: транспортная поза (было 90/90/90)

// ---------- Три дальномера HC-SR04 (как в ver_6; пока USE_SONARS = false) ----------
const uint8_t NS = 3;
const uint8_t S_C = 0, S_L = 1, S_R = 2;
const uint8_t TRIG_PIN[NS] = {8, 13, 10};
const uint8_t ECHO_PIN[NS] = {9, A3, 11};
const bool LEFT_SONAR = USE_SONARS && !REAR_B;
const uint8_t SONAR_ORDER[4] = {S_C, S_L, S_C, S_R};
const unsigned long SONAR_SLOT_MS = 33;
const unsigned long ECHO_MAX_US   = 20000;
const uint16_t NO_ECHO   = 999;
const uint16_t NO_SENSOR = 0;

// ---------- Протокол ----------
const uint8_t CMD_START = 0xA5;
const uint8_t PAR_START = 0xA6;
const uint8_t TLM_START = 0x5B;
const uint8_t WHL_START = 0x5C;
const uint8_t CFG_START = 0x5D;  // ver_7: кадр настроек
const uint8_t BAT_START = 0x5E;  // ver_8: кадр АКБ и порогов
const uint8_t ADC_START = 0x5F;  // ver_10: кадр АЦП ADS1115
const uint8_t CMD_LEN   = 9;
const uint8_t PAR_LEN   = 5;
const uint8_t TLM_LEN   = 23;
const uint8_t WHL_LEN   = 19;
const uint8_t CFG_LEN   = 30;
const uint8_t BAT_LEN   = 6;
const uint8_t ADC_LEN   = 7;     // ver_10: 0x5F, значение int16, флаги, MUX, усиление, CRC8
const uint8_t FLAG_PID_OFF = 0x01;

// ---------- Поведение ----------
const unsigned long WATCHDOG_MS  = 300;
const unsigned long TELEMETRY_MS = 50;   // 20 Гц
const unsigned long CTRL_MS      = 20;   // период регулятора, 50 Гц
const uint8_t       WIN          = 5;    // ver_7: окно измерения скорости, шагов (5 × 20 мс = 100 мс)
const uint16_t      STOP_DIST_CM = 15;   // ver_8: значения после включения; Pi меняет параметрами 15/16
const uint16_t      SIDE_STOP_CM = 10;
const unsigned long BAD_ENC_MS   = 1000; // энкодер молчит при живом соседе дольше — неисправен
const unsigned long REV_ENC_MS   = 500;  // энкодер считает против соседа дольше — неисправен
const unsigned long REV_FB_MS    = 300;  // ver_7: борт считает против цели дольше — без обратной связи
const unsigned long RECOVER_MS   = 400;  // ver_7: энкодеры снова подтверждают движение — регулятор включается
const float         I_MAX_PCT    = 40;
const uint8_t       HOLD_STEPS   = 8;    // ver_7: обрыв обоих энкодеров борта до 160 мс не дёргает ШИМ   // ver_7: интеграл даёт не больше ±40 % ШИМ

// ---------- ver_10: АЦП ADS1115 на шине A4/A5 ----------
const uint8_t ADS_ADDR = 0x48;           // ADDR модуля на GND → 0x48
const uint8_t ADS_DR_BITS = 0b100;       // скорость преобразования: 128 SPS
const uint8_t ADS_MUX_DEFAULT = 4;       // AIN0 − GND (одноэлементный)
const uint8_t ADS_GAIN_DEFAULT = 1;      // ±4.096 В (1 LSB = 125 мкВ)
const unsigned long ADS_RETRY_MS = 2000; // повтор инициализации, если АЦП не отвечает

// Биты статуса
const uint8_t ST_NO_CMD    = 0x01;
const uint8_t ST_OBSTACLE  = 0x02;
const uint8_t ST_BAD_CRC   = 0x04;
const uint8_t ST_OBST_L    = 0x08;
const uint8_t ST_OBST_R    = 0x10;
const uint8_t ST_SONAR_ERR = 0x20;
const uint8_t ST_IMU_ERR   = 0x40;
const uint8_t ST_STALL     = 0x80;   // ver_7: борт едет без обратной связи (раньше — «борт выключен»)

// Причины езды без обратной связи (байт 21 телеметрии)
const uint8_t FB_OK = 0, FB_SILENT = 1, FB_REVERSED = 2;

// ---------- Настройки ходовой: значения по умолчанию и EEPROM ----------
struct Cfg {
  uint16_t magic;
  float kp, ki, kd, kf;
  float maxTps;      // имп/с при команде 100 %
  float accel;       // %/с — плавный разгон цели
  uint16_t fbMs;     // мс без подтверждения движения → езда без обратной связи (0 — не проверять)
  float start[2];    // % ШИМ, с которого борт трогается (левый, правый)
  float slope[2];    // имп/с на 1 % ШИМ сверх старта
  uint8_t encMask;   // биты 0..3 — инверсия энкодеров, бит 4 — энкодеры бортов перепутаны
  uint8_t crc;
};
const uint16_t CFG_MAGIC = 0x5207;
const int      CFG_ADDR  = 0;

Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

// ---------- Состояние ----------
uint8_t buf[CMD_LEN];
uint8_t pos = 0, need = 0;
unsigned long lastCmd = 0, lastTlm = 0, lastCtrl = 0, lastSonar = 0, lastImuTry = 0, lastAdsTry = 0;
bool tooClose = false;
uint16_t dist[NS] = {NO_SENSOR, NO_SENSOR, NO_SENSOR};
uint8_t sonarStep = 0;
bool badCrc = false;
bool rotStopped = true;
bool pidOn = true;
bool imuOk = false;
bool cfgRequested = false;
uint16_t stopC = STOP_DIST_CM, stopS = SIDE_STOP_CM;   // ver_8: пороги остановки, см
float vbatAdc = -1;                                      // ver_8: АЦП АКБ, среднее (−1 — ещё не мерили)
uint8_t lastParam = 0;

// ver_10: состояние АЦП ADS1115
bool    adsOk   = false;   // отвечает на шине (после удачной инициализации)
int16_t adsVal  = 0;       // последнее сырое значение (int16, старшим байтом вперёд в кадре)
uint8_t adsMux  = ADS_MUX_DEFAULT;
uint8_t adsGain = ADS_GAIN_DEFAULT;

volatile int16_t encCount[NW] = {0, 0, 0, 0};
volatile uint8_t lastRearA[2] = {0, 0};
volatile int8_t  rearDir[2]   = {1, 1};
uint8_t encInvBits = ENC_MASK_DEFAULT & 0x0F;   // копия для прерываний не нужна: знак берётся в readEnc
uint8_t encSwap = 0;                            // 1 — энкодеры левого борта стоят на правых выводах и наоборот

struct Wheel {
  int16_t lastCnt = 0;
  int16_t d = 0;
  float tps = 0;
  bool bad = false;
  unsigned long badSince = 0, revSince = 0;
};
Wheel wh[NW];

// Один борт
struct Side {
  float cmd = 0;          // команда, % (скорости или ШИМ)
  float target = 0;       // цель после плавного разгона, %
  float tps = 0;          // измеренная скорость борта, имп/с (окно WIN шагов)
  float measPct = 0;      // она же в % от MAX_TPS
  float integ = 0;        // интеграл ошибки, %·с
  float out = 0;          // ШИМ, %
  int32_t acc2 = 0;       // путь борта ×2
  int16_t win[WIN];       // путь ×2 за каждый из последних шагов
  float winDt[WIN];
  uint8_t wi = 0;
  int16_t lastD2 = 0;     // ver_7: путь ×2 на прошлом шаге и сколько шагов «держим» его при обрыве
  uint8_t hold = 0;
  uint8_t fb = FB_OK;     // ver_7: причина езды без обратной связи
  unsigned long silentSince = 0, revSince = 0, okSince = 0;
};
Side sd[2];

// Правка 14.11.2026: функции настроек стоят ПОСЛЕ описания всех struct. Arduino IDE вставляет
// прототипы функций перед первой функцией файла; если там ещё нет struct Side, компиляция падает.
Cfg cfg;
bool cfgFromEeprom = false;

void cfgDefaults() {
  cfg.magic = CFG_MAGIC;
  cfg.kp = 0.50;  cfg.ki = 2.50;  cfg.kd = 0.0;  cfg.kf = 1.00;
  cfg.maxTps = 1500;            // ≈ 190 об/мин колеса: столько борт JGA25 даёт с запасом при 9–10 В на моторе
  cfg.accel = 250;
  cfg.fbMs = 700;
  cfg.start[0] = cfg.start[1] = 20;   // % ШИМ — для JGA25 по два на борт (замерить: pid_diag calib)
  cfg.slope[0] = cfg.slope[1] = 20;   // имп/с на 1 % (100 % ШИМ ≈ 1600 имп/с)
  cfg.encMask = ENC_MASK_DEFAULT;
}

uint8_t cfgCrc(const Cfg &c) {
  const uint8_t *p = (const uint8_t *)&c;
  uint8_t x = 0x5A;
  for (uint8_t i = 0; i < offsetof(Cfg, crc); i++) x = (uint8_t)((x << 1) | (x >> 7)) ^ p[i];
  return x;
}

bool cfgLoad() {
  Cfg c;
  EEPROM.get(CFG_ADDR, c);
  if (c.magic != CFG_MAGIC || c.crc != cfgCrc(c)) return false;
  if (!(c.maxTps >= 50 && c.maxTps <= 5000)) return false;    // защита от мусора (в т.ч. NaN)
  for (uint8_t i = 0; i < 2; i++)
    if (!(c.start[i] >= 0 && c.start[i] <= 90 && c.slope[i] >= 1 && c.slope[i] <= 1000)) return false;
  if (!(c.kp >= 0 && c.kp < 100 && c.ki >= 0 && c.ki < 100 && c.kd >= 0 && c.kd < 100 && c.kf >= 0 && c.kf < 10)) return false;
  cfg = c;
  return true;
}

void cfgSave() {
  cfg.magic = CFG_MAGIC;
  cfg.crc = cfgCrc(cfg);
  EEPROM.put(CFG_ADDR, cfg);    // put пишет только изменившиеся байты
  cfgFromEeprom = true;
}

void cfgErase() {
  EEPROM.update(CFG_ADDR, 0xFF);
  EEPROM.update(CFG_ADDR + 1, 0xFF);
  cfgDefaults();
  cfgFromEeprom = false;
}

// ---------- CRC-8 (полином 0x07), как на Pi ----------
uint8_t crc8(const uint8_t *d, uint8_t n) {
  uint8_t c = 0;
  for (uint8_t i = 0; i < n; i++) {
    c ^= d[i];
    for (uint8_t b = 0; b < 8; b++)
      c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

// ---------- Прерывания энкодеров (как в ver_6) ----------
void isrEncFL() {
  bool a = PIND & _BV(2), b = PINB & _BV(3);     // ver_8: B — D11 = PB3
  encCount[FL] += (a == b) ? 1 : -1;
}
void isrEncFR() {
  bool a = PIND & _BV(3), b = PINC & _BV(1);
  encCount[FR] += (a == b) ? 1 : -1;
}
ISR(PCINT1_vect) {
  uint8_t p = PINC;
  uint8_t a = (p >> 2) & 1;
  if (a == lastRearA[0]) return;
  lastRearA[0] = a;
  if (REAR_B) encCount[RL] += (a == ((p >> 3) & 1)) ? 1 : -1;
  else        encCount[RL] += rearDir[0];
}
ISR(PCINT0_vect) {
  uint8_t p = PINB;
  uint8_t a = (p >> RR_A_BIT) & 1;
  if (a == lastRearA[1]) return;
  lastRearA[1] = a;
  if (REAR_B) encCount[RR] += (a == ((p >> 5) & 1)) ? 1 : -1;
  else        encCount[RR] += rearDir[1];
}

int16_t readEnc(uint8_t i) {
  noInterrupts();
  int16_t c = encCount[i];
  interrupts();
  return (encInvBits >> i) & 1 ? -c : c;
}

void applyEncMask() {
  encInvBits = cfg.encMask & 0x0F;
  encSwap = (cfg.encMask >> 4) & 1;
  for (uint8_t i = 0; i < NW; i++) {     // счётчики «с нуля», чтобы не было скачка скорости
    wh[i].lastCnt = readEnc(i);
    wh[i].tps = 0; wh[i].bad = false; wh[i].badSince = wh[i].revSince = 0;
  }
}

// ---------- Моторы ----------
void setMotor(int dirPin, int pwmPin, int v) {
  v = constrain(v, -100, 100);
  digitalWrite(dirPin, v >= 0 ? HIGH : LOW);
  analogWrite(pwmPin, map(abs(v), 0, 100, 0, 255));
}

void driveSides(int vL, int vR) {
  if (INVERT_L) vL = -vL;
  if (INVERT_R) vR = -vR;
  if (SWAP_SIDES) {
    setMotor(DIR_L, PWM_L, vR);
    setMotor(DIR_R, PWM_R, vL);
  } else {
    setMotor(DIR_L, PWM_L, vL);
    setMotor(DIR_R, PWM_R, vR);
  }
}

void stopMotors() {
  analogWrite(PWM_L, 0);
  analogWrite(PWM_R, 0);
  for (uint8_t i = 0; i < 2; i++) {
    sd[i].cmd = sd[i].target = sd[i].out = sd[i].integ = 0;
  }
}

// ---------- Колёса и исправность энкодеров (как в ver_6 + перепутанные борта) ----------
// Колёса борта s: переднее (s ^ encSwap), заднее (s ^ encSwap) + 2.
void wheelsStep(float dt, int16_t dSide2[2]) {
  unsigned long now = millis();
  for (uint8_t i = 0; i < NW; i++) {
    int16_t c = readEnc(i);
    wh[i].d = c - wh[i].lastCnt;
    wh[i].lastCnt = c;
    wh[i].tps = 0.5f * wh[i].tps + 0.5f * (wh[i].d / dt);
  }
  for (uint8_t s = 0; s < 2; s++) {
    uint8_t fi = s ^ encSwap;
    Wheel &f = wh[fi], &r = wh[fi + 2];
    if (pidOn) {
      for (uint8_t k = 0; k < 2; k++) {
        Wheel &me = k ? r : f, &other = k ? f : r;
        if (me.bad || other.bad) { me.badSince = me.revSince = 0; continue; }
        float pm = me.tps * 100.0f / cfg.maxTps, po = other.tps * 100.0f / cfg.maxTps;
        bool silent = fabs(po) > 20 && fabs(pm) < 2;
        bool rev = pm * po < 0 && fabs(pm) > 10 && fabs(po) > 10;
        if (silent) { if (!me.badSince) me.badSince = now; else if (now - me.badSince > BAD_ENC_MS) me.bad = true; }
        else me.badSince = 0;
        if (rev) {
          bool meWrong = pm * sd[s].out < 0;   // кто не совпадает с ШИМ, тот и неправ
          if (meWrong) { if (!me.revSince) me.revSince = now; else if (now - me.revSince > REV_ENC_MS) me.bad = true; }
        } else me.revSince = 0;
      }
    }
    int16_t af = abs(f.d), ar = abs(r.d);
    if (f.bad && !r.bad)      dSide2[s] = 2 * r.d;
    else if (r.bad && !f.bad) dSide2[s] = 2 * f.d;
    // ver_7: одно колесо на этом шаге молчит, а второе едет — пропал контакт (дребезг дюпона):
    // берём то, что едет, иначе скорость борта на мгновение падает вдвое и регулятор дёргает ШИМ
    else if (max(af, ar) >= 3 && min(af, ar) * 4 < max(af, ar)) dSide2[s] = 2 * (af > ar ? f.d : r.d);
    else                      dSide2[s] = f.d + r.d;
    if (!REAR_B) {
      int8_t dir = (fabs(f.tps) > 30 && !f.bad) ? (f.tps > 0 ? 1 : -1) : (sd[s].out >= 0 ? 1 : -1);
      uint8_t ri = fi;                       // индекс заднего колеса в rearDir: 0 — ЗЛ, 1 — ЗП
      rearDir[ri] = ((encInvBits >> (ri + 2)) & 1) ? -dir : dir;
    }
  }
}

uint8_t healthByte() {
  uint8_t h = 0;
  for (uint8_t i = 0; i < NW; i++) if (wh[i].bad) h |= (1 << i);
  if (REAR_B) h |= 0x10;
  if (USE_SONARS) h |= 0x20;
  if (LEFT_SONAR) h |= 0x40;
  return h;
}

// ---------- ver_7: регулятор скорости борта ----------
// Упреждение: ШИМ, при котором борт без регулятора поедет со скоростью tps (по замеру на роботе).
float feedForward(uint8_t s, float tps) {
  if (fabs(tps) < 1) return 0;
  float slope = max(cfg.slope[s], 1.0f);
  float u = cfg.kf * (cfg.start[s] + fabs(tps) / slope);
  u = constrain(u, 0.0f, 100.0f);
  return tps > 0 ? u : -u;
}

void sideReset(Side &s) {
  s.integ = 0;
  s.silentSince = s.revSince = s.okSince = 0;
}

void sideStep(uint8_t idx, int16_t d2, float dt) {
  Side &s = sd[idx];
  unsigned long now = millis();

  // 0. оба энкодера борта разом замолчали на ходу — физически так не бывает (колёса тормозят
  //    плавно), это пропал контакт или питание энкодеров: до HOLD_STEPS шагов считаем, что борт
  //    едет как на прошлом шаге. Дольше — дальше разберётся проверка обратной связи.
  if (d2 == 0 && abs(s.lastD2) >= 6 && s.hold < HOLD_STEPS && fabs(s.target) > 0.5f) {
    d2 = s.lastD2; s.hold++;
  } else {
    if (d2 != 0) s.hold = 0;
    s.lastD2 = d2;
  }
  // 1. скорость по окну WIN шагов (путь ×2 → среднее колёс)
  s.acc2 += d2;
  s.win[s.wi] = d2;
  s.winDt[s.wi] = dt;
  s.wi = (s.wi + 1) % WIN;
  int32_t sum = 0;
  float tsum = 0;
  for (uint8_t i = 0; i < WIN; i++) { sum += s.win[i]; tsum += s.winDt[i]; }
  float measPrev = s.measPct;
  s.tps = tsum > 0 ? (sum * 0.5f) / tsum : 0;
  s.measPct = s.tps * 100.0f / cfg.maxTps;

  // 2. плавный разгон цели
  float step = cfg.accel > 0 ? cfg.accel * dt : 1000;
  float prevTarget = s.target;
  s.target += constrain(s.cmd - s.target, -step, step);

  if (!pidOn) {                               // регулятор выключен: % = ШИМ, как в ver_4
    s.out = s.cmd; s.target = s.cmd; sideReset(s);
    return;
  }
  if (s.cmd == 0 && fabs(s.target) < 0.5f) {  // стоим
    s.target = 0; s.out = 0; s.integ = 0;
    s.silentSince = s.revSince = s.okSince = 0;   // причину (fb) не сбрасываем: её снимает подтверждение
    return;
  }
  if (prevTarget * s.target < 0) s.integ = 0;  // цель сменила знак — интеграл с нуля

  float T = s.target * cfg.maxTps / 100.0f;    // цель, имп/с
  float ff = feedForward(idx, T);

  // 3. проверка обратной связи
  if (cfg.fbMs > 0) {
    float aT = fabs(T), aM = fabs(s.tps);
    bool silent = fabs(s.out) >= cfg.start[idx] + 15 && aM < max(30.0f, 0.1f * aT);
    bool rev = s.tps * T < 0 && aM > 60;
    bool ok  = s.tps * T > 0 && aM > 0.5f * aT && aT > 60;
    if (s.fb == FB_OK) {
      if (silent) { if (!s.silentSince) s.silentSince = now; } else s.silentSince = 0;
      if (rev)    { if (!s.revSince) s.revSince = now; }       else s.revSince = 0;
      if (s.revSince && now - s.revSince > REV_FB_MS)          { s.fb = FB_REVERSED; sideReset(s); }
      else if (s.silentSince && now - s.silentSince > cfg.fbMs) { s.fb = FB_SILENT;  sideReset(s); }
    } else {
      if (ok) { if (!s.okSince) s.okSince = now; } else s.okSince = 0;
      if (s.okSince && now - s.okSince > RECOVER_MS) { s.fb = FB_OK; sideReset(s); }
    }
  }
  if (s.fb != FB_OK) {                         // езда без обратной связи: как ручной режим
    s.out = ff;
    return;
  }

  // 4. упреждение + ПИ(Д), ошибка в % от MAX_TPS
  float err = s.target - s.measPct;
  float dMeas = (s.measPct - measPrev) / dt;
  float u = ff + cfg.kp * err + cfg.ki * s.integ - cfg.kd * dMeas;
  bool satHi = u > 100 && err > 0, satLo = u < -100 && err < 0;
  if (!satHi && !satLo) s.integ += err * dt;   // защита от накопления: не копим, когда упёрлись
  float iLim = I_MAX_PCT / max(cfg.ki, 0.01f);
  s.integ = constrain(s.integ, -iLim, iLim);
  u = ff + cfg.kp * err + cfg.ki * s.integ - cfg.kd * dMeas;
  // не крутить против цели: тормозит трение, а не реверс (иначе дрожь у мёртвой зоны)
  if (s.target > 0) u = max(u, 0.0f);
  if (s.target < 0) u = min(u, 0.0f);
  s.out = constrain(u, -100.0f, 100.0f);
}

void control() {
  unsigned long now = millis();
  if (now - lastCtrl < CTRL_MS) return;
  float dt = (now - lastCtrl) / 1000.0f;
  lastCtrl = now;
  if (dt > 0.2f) dt = 0.2f;
  int16_t d2[2];
  wheelsStep(dt, d2);
  sideStep(0, d2[0], dt);
  sideStep(1, d2[1], dt);
  if (tooClose) {
    for (uint8_t i = 0; i < 2; i++)
      if (sd[i].cmd > 0) { sd[i].cmd = 0; sd[i].target = min(sd[i].target, 0.0f); }
    for (uint8_t i = 0; i < 2; i++)
      if (sd[i].out > 0 && sd[i].cmd >= 0) { sd[i].out = 0; sd[i].integ = 0; }
  }
  driveSides((int)lround(sd[0].out), (int)lround(sd[1].out));
}

// ---------- Сервоприводы ----------
void setServo(uint8_t ch, uint8_t angle) {
  angle = constrain(angle, 0, 180);
  pca.setPWM(ch, 0, map(angle, 0, 180, 102, 512));
}

// ---------- Дальномеры (как в ver_6) ----------
bool sonarPresent(uint8_t i) {
  if (!USE_SONARS) return false;
  if (i == S_R && (TRIG_PIN[S_R] == RR_A_PIN || ECHO_PIN[S_R] == RR_A_PIN)) return false;
  if (TRIG_PIN[i] == ENC_B[FL] || ECHO_PIN[i] == ENC_B[FL]) return false;   // ver_8: D11 — энкодер ПЛ-B
  return i != S_L || LEFT_SONAR;
}

uint16_t readDistanceCm(uint8_t i) {
  uint8_t trig = TRIG_PIN[i], echo = ECHO_PIN[i];
  if (digitalRead(echo) == HIGH) return dist[i];
  digitalWrite(trig, LOW);  delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long t0 = micros();
  while (digitalRead(echo) == LOW)
    if (micros() - t0 > 3000UL) return NO_SENSOR;
  unsigned long t1 = micros();
  while (digitalRead(echo) == HIGH)
    if (micros() - t1 > ECHO_MAX_US) return NO_ECHO;
  unsigned long us = micros() - t1;
  uint16_t cm = us / 58;
  return cm < 2 ? 2 : cm;
}

bool frontBlocked() {
  bool c = dist[S_C] != NO_SENSOR && dist[S_C] < stopC;
  bool l = dist[S_L] != NO_SENSOR && dist[S_L] < stopS;
  bool r = dist[S_R] != NO_SENSOR && dist[S_R] < stopS;
  return c || l || r;
}

void pollSonars() {
  if (!USE_SONARS) return;
  if (millis() - lastSonar < SONAR_SLOT_MS) return;
  lastSonar = millis();
  uint8_t i = SONAR_ORDER[sonarStep];
  sonarStep = (sonarStep + 1) % 4;
  if (!sonarPresent(i)) return;
  dist[i] = readDistanceCm(i);
  tooClose = frontBlocked();
  if (tooClose && (sd[0].cmd > 0 || sd[1].cmd > 0)) {
    for (uint8_t k = 0; k < 2; k++)
      if (sd[k].cmd > 0) { sd[k].cmd = sd[k].target = sd[k].out = sd[k].integ = 0; }
    driveSides((int)sd[0].out, (int)sd[1].out);
  }
}

// ---------- MPU-6050 (необязателен) ----------
bool imuInit() {
  Wire.beginTransmission(0x68);
  Wire.write(0x6B); Wire.write(0);
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(0x68);
  Wire.write(0x1A); Wire.write(3);
  Wire.endTransmission();
  Wire.beginTransmission(0x68);
  Wire.write(0x1B); Wire.write(0);
  return Wire.endTransmission() == 0;
}

int16_t readGyroZ() {
  if (!imuOk) {
    if (millis() - lastImuTry > 2000) {
      lastImuTry = millis();
      imuOk = imuInit();
    }
    if (!imuOk) return 0;
  }
  Wire.beginTransmission(0x68);
  Wire.write(0x47);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(0x68, 2) != 2) {
    imuOk = false;
    return 0;
  }
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

// ---------- ver_10: АЦП ADS1115 (необязателен, как MPU-6050) ----------
// Конфигурационное слово: OS=1 (запуск), MUX (12..14), PGA (9..11), MODE=0 (непрерывно),
// DR=100 (128 SPS, 5..7), компаратор выключен (COMP_QUE=11).
uint16_t adsCfgWord() {
  return 0x8000 | ((uint16_t)adsMux << 12) | ((uint16_t)adsGain << 9)
       | ((uint16_t)ADS_DR_BITS << 5) | 0x03;
}

bool adsWriteCfg() {
  uint16_t c = adsCfgWord();
  Wire.beginTransmission(ADS_ADDR);
  Wire.write(0x01);                 // регистр конфигурации
  Wire.write((uint8_t)(c >> 8));
  Wire.write((uint8_t)(c & 0xFF));
  return Wire.endTransmission() == 0;
}

bool adsInit() {
  Wire.beginTransmission(ADS_ADDR); // есть ли кто-то на 0x48?
  if (Wire.endTransmission() != 0) return false;
  return adsWriteCfg();             // запускаем непрерывное преобразование
}

// Опрос в такт телеметрии (20 Гц, при 128 SPS — данные всегда свежие).
// Если модуля нет — пробуем переинициализировать каждые ADS_RETRY_MS (как MPU-6050).
void readAds() {
  if (!adsOk) {
    if (millis() - lastAdsTry < ADS_RETRY_MS) return;
    lastAdsTry = millis();
    adsOk = adsInit();
    if (!adsOk) return;
  }
  Wire.beginTransmission(ADS_ADDR);
  Wire.write(0x00);                 // указатель регистра — результат преобразования
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(ADS_ADDR, 2) != 2) {
    adsOk = false;                  // модуль отвалился: с следующего раза пробуем снова
    return;
  }
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  adsVal = (int16_t)((hi << 8) | lo);
}

// ---------- Обработка пришедших кадров ----------
void resetRegulators() {
  for (uint8_t i = 0; i < 2; i++) { sideReset(sd[i]); sd[i].fb = FB_OK; }
  for (uint8_t i = 0; i < NW; i++) { wh[i].bad = false; wh[i].badSince = wh[i].revSince = 0; }
}

void handleCommand() {
  if (crc8(buf, CMD_LEN - 1) != buf[CMD_LEN - 1]) { badCrc = true; return; }
  float vL = (int8_t)buf[1];
  float vR = (int8_t)buf[2];
  if (tooClose) {
    if (vL > 0) vL = 0;
    if (vR > 0) vR = 0;
  }
  bool wantPid = !(buf[7] & FLAG_PID_OFF);
  if (wantPid != pidOn) {                   // смена режима — регулятор и отметки с нуля
    pidOn = wantPid;
    resetRegulators();
  }
  sd[0].cmd = vL;
  sd[1].cmd = vR;
  for (uint8_t i = 0; i < 4; i++) setServo(SERVO_CH[i], buf[3 + i]);
  rotStopped = false;
  lastCmd = millis();
}

void handleParam() {
  if (crc8(buf, PAR_LEN - 1) != buf[PAR_LEN - 1]) { badCrc = true; return; }
  int16_t v = (int16_t)((buf[2] << 8) | buf[3]);
  switch (buf[1]) {
    case 0: cfgRequested = true; break;
    case 1: cfg.kp = v / 100.0f; break;
    case 2: cfg.ki = v / 100.0f; break;
    case 3: cfg.kd = v / 100.0f; break;
    case 4: cfg.kf = v / 100.0f; break;
    case 5: if (v >= 50) cfg.maxTps = v; break;
    case 6: break;                                        // ver_7: DEADBAND не используется
    case 7: cfg.accel = max(v, (int16_t)0); break;
    case 8: cfg.fbMs = max(v, (int16_t)0); break;
    case 9:  cfg.start[0] = constrain(v, 0, 900) / 10.0f; break;
    case 10: cfg.start[1] = constrain(v, 0, 900) / 10.0f; break;
    case 11: if (v >= 10) cfg.slope[0] = v / 10.0f; break;
    case 12: if (v >= 10) cfg.slope[1] = v / 10.0f; break;
    case 13: cfg.encMask = v & 0x1F; applyEncMask(); break;
    case 15: stopC = constrain(v, 0, 200); lastParam = 15 & 0x0F; return;   // ver_8: без сброса интеграла
    case 16: stopS = constrain(v, 0, 200); lastParam = 16 & 0x0F; return;
    case 17: adsMux = constrain(v, 0, 7); adsOk = adsWriteCfg();            // ver_10: вход АЦП
             lastParam = 17 & 0x0F; lastAdsTry = millis(); return;
    case 18: adsGain = constrain(v, 0, 5); adsOk = adsWriteCfg();           // ver_10: усиление АЦП
             lastParam = 18 & 0x0F; lastAdsTry = millis(); return;
    case 14:
      if (v == 1) cfgSave();
      else if (v == 2) { cfgErase(); applyEncMask(); }
      else if (v == 3) { cfgFromEeprom = cfgLoad(); applyEncMask(); }
      else return;
      break;
    default: return;
  }
  lastParam = buf[1];
  for (uint8_t i = 0; i < 2; i++) sd[i].integ = 0;
}

void readSerial() {
  while (Serial.available() > 0) {
    uint8_t b = Serial.read();
    if (pos == 0) {
      if (b == CMD_START) need = CMD_LEN;
      else if (b == PAR_START) need = PAR_LEN;
      else continue;
    }
    buf[pos++] = b;
    if (pos == need) {
      if (need == CMD_LEN) handleCommand(); else handleParam();
      pos = 0;
    }
  }
}

// ---------- Телеметрия ----------
void put16(uint8_t *t, uint8_t i, uint16_t v) { t[i] = v >> 8; t[i + 1] = v & 0xFF; }
int16_t clip16(float v) { return (int16_t)constrain(v, -32000, 32000); }

void sendConfig() {
  uint8_t c[CFG_LEN];
  c[0] = CFG_START;
  int16_t v[14] = {FW_VERSION, clip16(cfg.kp * 100), clip16(cfg.ki * 100), clip16(cfg.kd * 100),
                   clip16(cfg.kf * 100), clip16(cfg.maxTps), clip16(cfg.accel), (int16_t)cfg.fbMs,
                   clip16(cfg.start[0] * 10), clip16(cfg.start[1] * 10),
                   clip16(cfg.slope[0] * 10), clip16(cfg.slope[1] * 10),
                   (int16_t)cfg.encMask, (int16_t)(cfgFromEeprom ? 1 : 0)};
  for (uint8_t i = 0; i < 14; i++) put16(c, 1 + 2 * i, (uint16_t)v[i]);
  c[CFG_LEN - 1] = crc8(c, CFG_LEN - 1);
  Serial.write(c, CFG_LEN);
}

void sendTelemetry(int16_t gz, uint8_t status) {
  uint8_t t[TLM_LEN];
  t[0] = TLM_START;
  put16(t, 1, dist[S_C]);
  put16(t, 3, dist[S_L]);
  put16(t, 5, dist[S_R]);
  put16(t, 7, (uint16_t)gz);
  put16(t, 9, (uint16_t)(int16_t)(sd[0].acc2 >> 1));
  put16(t, 11, (uint16_t)(int16_t)(sd[1].acc2 >> 1));
  put16(t, 13, (uint16_t)clip16(sd[0].tps));
  put16(t, 15, (uint16_t)clip16(sd[1].tps));
  t[17] = (uint8_t)(int8_t)lround(sd[0].out);
  t[18] = (uint8_t)(int8_t)lround(sd[1].out);
  t[19] = status;
  t[20] = (pidOn ? 0x01 : 0) | (imuOk ? 0x02 : 0) | (cfgFromEeprom ? 0x04 : 0) | (uint8_t)(lastParam << 4);
  t[21] = 0x80 | (sd[0].fb & 3) | ((sd[1].fb & 3) << 2);
  t[22] = crc8(t, TLM_LEN - 1);
  Serial.write(t, TLM_LEN);

  uint8_t w[WHL_LEN];
  w[0] = WHL_START;
  for (uint8_t i = 0; i < NW; i++) {
    put16(w, 1 + 2 * i, (uint16_t)wh[i].lastCnt);
    put16(w, 9 + 2 * i, (uint16_t)clip16(wh[i].tps));
  }
  w[17] = healthByte();
  w[18] = crc8(w, WHL_LEN - 1);
  Serial.write(w, WHL_LEN);

  if (USE_VBAT) {                                  // ver_8: кадр АКБ и порогов
    uint8_t b[BAT_LEN];
    b[0] = BAT_START;
    put16(b, 1, vbatAdc < 0 ? 0xFFFF : (uint16_t)lround(vbatAdc * 16));
    b[3] = (uint8_t)min(stopC, (uint16_t)255);
    b[4] = (uint8_t)min(stopS, (uint16_t)255);
    b[5] = crc8(b, BAT_LEN - 1);
    Serial.write(b, BAT_LEN);
  }

  // ver_10: кадр АЦП ADS1115 — шлётся ВСЕГДА (флаг говорит, отвечает ли модуль),
  // чтобы Pi отличал «прошивка ver_10 без АЦП» от старой прошивки без кадра 0x5F
  uint8_t a[ADC_LEN];
  a[0] = ADC_START;
  put16(a, 1, (uint16_t)adsVal);
  a[3] = adsOk ? 0x01 : 0x00;
  a[4] = adsMux;
  a[5] = adsGain;
  a[6] = crc8(a, ADC_LEN - 1);
  Serial.write(a, ADC_LEN);

  if (cfgRequested) { cfgRequested = false; sendConfig(); }
}

// ver_8: напряжение АКБ — АЦП A0 к внутренним 1,1 В, скользящее среднее (~0,8 с при 20 Гц)
void readVbat() {
  if (!USE_VBAT) return;
  int a = analogRead(VBAT_PIN);
  vbatAdc = vbatAdc < 0 ? a : vbatAdc + 0.06f * (a - vbatAdc);
}

// ===================================================================
void setup() {
  Serial.begin(115200);

  pinMode(DIR_L, OUTPUT); pinMode(PWM_L, OUTPUT);
  pinMode(DIR_R, OUTPUT); pinMode(PWM_R, OUTPUT);
  if (USE_SONARS) {
    for (uint8_t i = 0; i < NS; i++) {
      if (!sonarPresent(i)) continue;
      pinMode(TRIG_PIN[i], OUTPUT);
      digitalWrite(TRIG_PIN[i], LOW);
      pinMode(ECHO_PIN[i], INPUT);
      dist[i] = NO_ECHO;
    }
  }
  cfgDefaults();
  cfgFromEeprom = cfgLoad();

  for (uint8_t i = 0; i < NW; i++) {
    pinMode(ENC_A[i], INPUT_PULLUP);
    if (i < 2 || REAR_B) pinMode(ENC_B[i], INPUT_PULLUP);
  }
  attachInterrupt(digitalPinToInterrupt(ENC_A[FL]), isrEncFL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_A[FR]), isrEncFR, CHANGE);
  lastRearA[0] = (PINC >> 2) & 1;
  lastRearA[1] = (PINB >> RR_A_BIT) & 1;
  PCMSK1 = _BV(PCINT10);
  PCMSK0 = _BV(RR_A_BIT);
  PCIFR  = _BV(PCIF0) | _BV(PCIF1);
  PCICR |= _BV(PCIE0) | _BV(PCIE1);
  stopMotors();
  for (uint8_t i = 0; i < 2; i++)
    for (uint8_t k = 0; k < WIN; k++) { sd[i].win[k] = 0; sd[i].winDt[k] = CTRL_MS / 1000.0f; }

  if (USE_VBAT) {                                  // ver_8: внутреннее опорное 1,1 В для АКБ
    analogReference(INTERNAL);
    for (uint8_t i = 0; i < 4; i++) analogRead(VBAT_PIN);   // первые замеры после смены опорного — мимо
  }

  Wire.begin();
  Wire.setWireTimeout(3000, true);
  imuOk = imuInit();
  lastImuTry = millis();

  adsOk = adsInit();                               // ver_10: АЦП ADS1115 (не обязателен)
  lastAdsTry = millis();

  pca.begin();
  pca.setPWMFreq(50);
  for (uint8_t i = 0; i < 4; i++) {
    setServo(SERVO_CH[i], SERVO_HOME[i]);
    delay(300);
  }
  applyEncMask();
  lastCtrl = millis();
}

void loop() {
  readSerial();                                   // 1. команды и параметры от Pi

  bool noCmd = millis() - lastCmd > WATCHDOG_MS;  // 2. watchdog
  if (noCmd) {
    stopMotors();
    if (!rotStopped) {
      setServo(SERVO_CH[ROT_IDX], ROT_STOP);
      rotStopped = true;
    }
  }

  control();                                      // 3. регулятор 50 Гц
  pollSonars();                                   // 4. дальномеры (если есть)

  if (millis() - lastTlm >= TELEMETRY_MS) {       // 5. телеметрия 20 Гц
    lastTlm = millis();
    uint8_t status = 0;
    if (noCmd)    status |= ST_NO_CMD;
    if (tooClose) status |= ST_OBSTACLE;
    if (dist[S_L] != NO_SENSOR && dist[S_L] < SIDE_STOP_CM) status |= ST_OBST_L;
    if (dist[S_R] != NO_SENSOR && dist[S_R] < SIDE_STOP_CM) status |= ST_OBST_R;
    for (uint8_t i = 0; i < NS; i++)
      if (sonarPresent(i) && dist[i] == NO_SENSOR) status |= ST_SONAR_ERR;
    if (badCrc)   status |= ST_BAD_CRC;
    badCrc = false;
    int16_t gz = readGyroZ();
    readVbat();
    readAds();                                    // ver_10: опрос ADS1115
    if (!imuOk)   status |= ST_IMU_ERR;
    if (sd[0].fb != FB_OK || sd[1].fb != FB_OK) status |= ST_STALL;
    sendTelemetry(gz, status);
  }
}
